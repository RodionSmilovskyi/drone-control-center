import time
import os
import numpy as np
import subprocess
import signal
import sys
import select
try:
    import tty
    import termios
except ImportError:
    tty = None
    termios = None
import threading
import zmq
import json
from rich.console import Console
from rich.layout import Layout
from rich.panel import Panel
from rich.live import Live
from rich.text import Text
from rich.table import Table
from core.shared_memory_manager import (
    SharedMemoryManager,
    SENSOR_SHM_FLOATS,
    SENSOR_SHM_BYTES,
    SENSOR_HEALTH_DOWN_TOF,
    SENSOR_HEALTH_FRONT_TOF,
    SENSOR_HEALTH_OPFLOW,
)

# Global state
shutting_down = False
current_mode = "disarmed"
MAX_ALTITUDE = 3.0
MAX_XY_SHIFT = 1.0
SHIFT_Z_STEP = round(0.05 / MAX_ALTITUDE, 3)  # ~0.017 (+5cm per step)
SHIFT_XY_STEP = round(0.05 / MAX_XY_SHIFT, 3)  # 0.05 (+5cm per step)
desired_shift_z = round(0.4 / MAX_ALTITUDE, 3)  # +0.133 (+0.40m default vertical shift)
desired_shift_x = 0.0
desired_shift_y = 0.0
mode_lock = threading.Lock()

BATTERY_CELLS = 4
BATTERY_MIN_CONNECTED_V = 5.0
BATTERY_LOW_CELL_V = 3.70   # 14.80 V for 4S
BATTERY_CRIT_CELL_V = 3.50  # 14.00 V for 4S
BATTERY_MAX_CELL_V = 4.30   # 17.20 V for 4S
BATTERY_STALE_SEC = 3.5

def publish_mode_cmd(pub_socket):
    """Sends current flight mode and desired 3D shifts via non-blocking ZMQ."""
    payload = json.dumps({
        "mode": current_mode,
        "shift_z": round(desired_shift_z, 3),
        "shift_x": round(desired_shift_x, 3),
        "shift_y": round(desired_shift_y, 3),
    })
    try:
        pub_socket.send_string(payload, flags=zmq.NOBLOCK)
    except zmq.Again:
        pass

def signal_handler(sig, frame):
    global shutting_down
    shutting_down = True

def evaluate_sensor_health(heartbeats: np.ndarray, sensor_data: np.ndarray, now: float = None) -> dict:
    """Computes service + per-sensor hardware health from heartbeats and obs[9] bitmask."""
    if now is None:
        now = time.time()
    sensors_hb_ok = bool(heartbeats is not None and len(heartbeats) > 0 and heartbeats[0] > 0 and (now - heartbeats[0]) < 1.0)
    mask = int(round(sensor_data[9])) if (sensor_data is not None and len(sensor_data) > 9) else 0
    down_tof_ok = sensors_hb_ok and bool(mask & SENSOR_HEALTH_DOWN_TOF)
    front_tof_ok = sensors_hb_ok and bool(mask & SENSOR_HEALTH_FRONT_TOF)
    opflow_ok = sensors_hb_ok and bool(mask & SENSOR_HEALTH_OPFLOW)
    all_sensors_ok = sensors_hb_ok and down_tof_ok and front_tof_ok and opflow_ok

    if not sensors_hb_ok:
        sensors_label, sensors_style = "Fail", "bold red"
    elif all_sensors_ok:
        sensors_label, sensors_style = "Ok", "bold green"
    else:
        sensors_label, sensors_style = "Degraded", "bold yellow"

    return {
        "sensors_hb_ok": sensors_hb_ok,
        "down_tof_ok": down_tof_ok,
        "front_tof_ok": front_tof_ok,
        "opflow_ok": opflow_ok,
        "all_sensors_ok": all_sensors_ok,
        "sensors_label": sensors_label,
        "sensors_style": sensors_style,
    }


def evaluate_battery_status(
    vbat,
    vbat_ts: float,
    now: float = None,
    cells: int = BATTERY_CELLS,
) -> dict:
    """Evaluates 4S battery voltage health, per-cell readout, and warning message."""
    if now is None:
        now = time.time()
    if vbat is None or vbat_ts <= 0.0 or (now - vbat_ts) > BATTERY_STALE_SEC:
        return {
            "state": "stale",
            "vbat": None,
            "per_cell": None,
            "label": "N/A",
            "style": "dim",
            "warning": "",
        }
    if vbat < BATTERY_MIN_CONNECTED_V:
        return {
            "state": "usb",
            "vbat": float(vbat),
            "per_cell": None,
            "label": f"USB / No LiPo ({vbat:.1f}V)",
            "style": "dim",
            "warning": "",
        }

    per_cell = float(vbat) / float(cells)
    if per_cell > BATTERY_MAX_CELL_V:
        return {
            "state": "high",
            "vbat": float(vbat),
            "per_cell": per_cell,
            "label": f"{vbat:.2f}V ({per_cell:.2f}V/c) HIGH!",
            "style": "bold red",
            "warning": "BATTERY VOLTAGE TOO HIGH!",
        }
    if per_cell < BATTERY_CRIT_CELL_V:
        return {
            "state": "critical",
            "vbat": float(vbat),
            "per_cell": per_cell,
            "label": f"{vbat:.2f}V ({per_cell:.2f}V/c) CRIT!",
            "style": "bold red",
            "warning": "CRITICAL BATTERY — DISARM / LAND NOW!",
        }
    if per_cell < BATTERY_LOW_CELL_V:
        return {
            "state": "low",
            "vbat": float(vbat),
            "per_cell": per_cell,
            "label": f"{vbat:.2f}V ({per_cell:.2f}V/c) LOW",
            "style": "bold yellow",
            "warning": "LOW BATTERY — LAND / RECHARGE SOON",
        }
    return {
        "state": "ok",
        "vbat": float(vbat),
        "per_cell": per_cell,
        "label": f"{vbat:.2f}V ({per_cell:.2f}V/c) Ok",
        "style": "bold green",
        "warning": "",
    }


def get_status_table(
    heartbeats: np.ndarray,
    sensor_data: np.ndarray = None,
    battery_status: dict = None,
) -> Table:
    """Creates the status block with dynamic health for all core services and sensors."""
    if battery_status is None:
        battery_status = evaluate_battery_status(None, 0.0)
    table = Table.grid(padding=(0, 1))
    table.add_column(style="bold white")
    table.add_column()

    now = time.time()
    health = evaluate_sensor_health(heartbeats, sensor_data, now=now)

    def get_status_style(hb_time):
        if hb_time > 0 and (now - hb_time) < 1.0:
            return "Ok", "bold green"
        return "Fail", "bold red"

    def ok_fail(flag: bool):
        return ("Ok", "bold green") if flag else ("Fail", "bold red")

    table.add_row("Sensors:", f"[{health['sensors_style']}]{health['sensors_label']}[/{health['sensors_style']}]")
    for sub_label, flag in (
        ("  Down ToF:", health["down_tof_ok"]),
        ("  Front ToF:", health["front_tof_ok"]),
        ("  OpFlow (0x49):", health["opflow_ok"]),
    ):
        text, style = ok_fail(flag)
        table.add_row(sub_label, f"[{style}]{text}[/{style}]")

    # Indices: 1: Inference, 2: FC
    for label, hb in (
        ("Inference:", heartbeats[1]),
        ("FC:", heartbeats[2]),
    ):
        text, style = get_status_style(hb)
        table.add_row(label, f"[{style}]{text}[/{style}]")

    table.add_row("Battery:", f"[{battery_status['style']}]{battery_status['label']}[/{battery_status['style']}]")

    return table

def get_sensor_table(data: np.ndarray) -> Table:
    """Creates a table for sensor readings."""
    table = Table(title="Live Sensor Data", show_header=True, header_style="bold magenta")
    table.add_column("Sensor", style="dim")
    table.add_column("Value", justify="right")
    
    labels = ["Altitude", "Front Dist", "Shift X", "Shift Y", "Velocity X", "Velocity Y"]
    for i, label in enumerate(labels):
        val = data[i] if i < len(data) else 0.0
        table.add_row(label, f"{val: .3f}")
    
    # Show heartbeat age
    heartbeat = data[6] if len(data) > 6 else 0.0
    diff = time.time() - heartbeat if heartbeat > 0 else 0.0
    table.add_section()
    table.add_row("Heartbeat age", f"[cyan]{diff: .2f}s[/cyan]")
    
    return table

def get_rc_table(rc_commands: list) -> Table:
    """Creates a table for RC commands."""
    table = Table(title="RC Commands", show_header=True, header_style="bold yellow")
    table.add_column("Channel", style="dim")
    table.add_column("Value", justify="right")
    
    channels = ["Roll", "Pitch", "Throttle", "Yaw", "Aux1", "Aux2"]
    for i, label in enumerate(channels):
        val = rc_commands[i] if i < len(rc_commands) else 1000
        table.add_row(label, str(val))
    
    return table

def get_mode_panel(
    mode: str,
    rc_commands: list,
    shift_z: float,
    shift_x: float = 0.0,
    shift_y: float = 0.0,
    battery_status: dict = None,
) -> Panel:
    """Creates a panel displaying the current operating mode, desired 3D shifts, and RC summary."""
    mode_colors = {
        "disarmed": "bold red",
        "armed": "bold green",
        "ai": "bold yellow"
    }
    color = mode_colors.get(mode, "bold white")
    
    mode_text = Text(f"{mode.upper()}", style=f"{color} underline")
    shift_z_text = Text(f"\nShift Z: {shift_z:+.3f} ({shift_z * MAX_ALTITUDE:+.2f}m)", style="bold cyan")
    shift_xy_text = Text(f"\nShift X/Y: {shift_x * MAX_XY_SHIFT:+.2f}m, {shift_y * MAX_XY_SHIFT:+.2f}m", style="cyan")
    rc_summary = Text(f"\nRC: {rc_commands[:4]}", style="dim")
    keys_legend = Text("\n[a]Arm [d]Disarm [x]AI [q]Quit\n[w/s]Z±5cm [i/k/j/l]XY±5cm [c]HoldXY", style="dim")
    
    parts = ["\n", mode_text, "\n", shift_z_text, shift_xy_text, "\n", rc_summary, "\n", keys_legend]
    if battery_status and battery_status.get("warning"):
        parts.extend(["\n", Text(f"\n! {battery_status['warning']}", style=battery_status["style"])])
    content = Text.assemble(*parts)
    
    return Panel(content, title="[bold]System Status[/bold]", border_style=color.split()[-1], title_align="center")

def generate_dashboard(
    sensor_data: np.ndarray,
    heartbeats: np.ndarray,
    mode: str,
    rc_commands: list,
    shift_z: float = 0.133,
    shift_x: float = 0.0,
    shift_y: float = 0.0,
    is_exiting: bool = False,
    battery_status: dict = None,
) -> Panel:
    """Generates the full dashboard panel."""
    if is_exiting:
        return Panel(
            Text("\n\nSYSTEM SHUTTING DOWN...\n\n", style="bold red", justify="center"),
            title="[bold blue]Drone Control Center[/bold blue]",
            border_style="red",
            expand=True
        )

    if battery_status is None:
        battery_status = evaluate_battery_status(None, 0.0)

    status_table = get_status_table(heartbeats, sensor_data, battery_status=battery_status)
    sensor_table = get_sensor_table(sensor_data)
    rc_table = get_rc_table(rc_commands)
    mode_panel = get_mode_panel(mode, rc_commands, shift_z, shift_x, shift_y, battery_status=battery_status)
    
    now = time.time()
    health = evaluate_sensor_health(heartbeats, sensor_data, now=now)
    system_ok = health["all_sensors_ok"] and \
                (heartbeats[1] > 0 and (now - heartbeats[1]) < 1.0) and \
                (heartbeats[2] > 0 and (now - heartbeats[2]) < 1.0)
    if not system_ok or battery_status["state"] in ("critical", "high"):
        status_border = "red"
    elif battery_status["state"] == "low":
        status_border = "yellow"
    else:
        status_border = "green"
    
    status_block = Panel(
        status_table,
        title="[bold]Statuses[/bold]",
        border_style=status_border,
        expand=False
    )
    
    # Create a layout for the internal content
    inner_layout = Layout()
    inner_layout.split_row(
        Layout(status_block, size=40),
        Layout(mode_panel, name="center"),
        Layout(Panel(rc_table, border_style="yellow"), name="rc"),
        Layout(Panel(sensor_table, border_style="cyan"), name="right")
    )
    
    return Panel(
        inner_layout,
        title="[bold blue]Drone Control Center[/bold blue]",
        border_style="bright_blue",
        expand=True
    )

def apply_key_command(
    char: str,
    mode: str,
    shift_z: float,
    shift_x: float,
    shift_y: float,
):
    """Pure state transition for dashboard keyboard commands."""
    char_lower = char.lower()
    new_mode = mode
    new_shift_z = shift_z
    new_shift_x = shift_x
    new_shift_y = shift_y
    should_publish = False
    should_quit = False

    if char_lower == 'a':
        new_mode = "armed"
        should_publish = (new_mode != mode)
    elif char_lower == 'd':
        new_mode = "disarmed"
        new_shift_x = 0.0
        new_shift_y = 0.0
        should_publish = (new_mode != mode) or (shift_x != 0.0) or (shift_y != 0.0)
    elif char_lower == 'x':
        new_mode = "ai"
        should_publish = (new_mode != mode)
    elif char_lower == 'w':
        new_shift_z = min(1.0, round(shift_z + SHIFT_Z_STEP, 3))
        should_publish = True
    elif char_lower == 's':
        new_shift_z = max(-1.0, round(shift_z - SHIFT_Z_STEP, 3))
        should_publish = True
    elif char_lower == 'i':
        new_shift_y = min(1.0, round(shift_y + SHIFT_XY_STEP, 3))
        should_publish = True
    elif char_lower == 'k':
        new_shift_y = max(-1.0, round(shift_y - SHIFT_XY_STEP, 3))
        should_publish = True
    elif char_lower == 'l':
        new_shift_x = min(1.0, round(shift_x + SHIFT_XY_STEP, 3))
        should_publish = True
    elif char_lower == 'j':
        new_shift_x = max(-1.0, round(shift_x - SHIFT_XY_STEP, 3))
        should_publish = True
    elif char_lower == 'c':
        new_shift_x = 0.0
        new_shift_y = 0.0
        should_publish = True
    elif char_lower == 'q':
        should_quit = True

    return new_mode, new_shift_z, new_shift_x, new_shift_y, should_publish, should_quit


def keyboard_listener(pub_socket):
    """Background thread to handle keyboard input."""
    global current_mode, desired_shift_z, desired_shift_x, desired_shift_y, shutting_down
    while not shutting_down:
        try:
            # sys.stdin.read(1) will block in this thread, which is fine
            char = sys.stdin.read(1)
            if not char:
                break

            with mode_lock:
                new_mode, new_sz, new_sx, new_sy, should_publish, should_quit = apply_key_command(
                    char, current_mode, desired_shift_z, desired_shift_x, desired_shift_y
                )
                current_mode = new_mode
                desired_shift_z = new_sz
                desired_shift_x = new_sx
                desired_shift_y = new_sy
                if should_publish:
                    publish_mode_cmd(pub_socket)
                if should_quit:
                    shutting_down = True
                    break
        except Exception:
            break

def main():
    console = Console()
    
    # Clear all .log files in logs/ so logging starts fresh
    try:
        logs_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
        if os.path.exists(logs_dir):
            for filename in os.listdir(logs_dir):
                if filename.endswith(".log"):
                    file_path = os.path.join(logs_dir, filename)
                    try:
                        # Truncate file so active file handles write from scratch
                        with open(file_path, "w") as f:
                            pass
                    except Exception as fe:
                        console.print(f"[yellow]Warning: Could not clear {filename}: {fe}[/]")
    except Exception as e:
        console.print(f"[yellow]Warning: Could not clear logs directory: {e}[/]")

    # Register signals for graceful exit
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    # ZMQ setup
    zmq_context = zmq.Context()
    pub_socket = zmq_context.socket(zmq.PUB)
    pub_socket.setsockopt(zmq.CONFLATE, 1)
    # Using a standard port for local pub/sub
    try:
        pub_socket.bind("tcp://127.0.0.1:5555")
    except Exception as e:
        console.print(f"[bold red]ZMQ Bind Error (Mode Pub):[//] {e}")

    # SUB to inference for RC commands
    rc_sub = zmq_context.socket(zmq.SUB)
    rc_sub.setsockopt(zmq.CONFLATE, 1)  # Keep only the last message
    rc_sub.connect("tcp://127.0.0.1:5556")
    rc_sub.setsockopt_string(zmq.SUBSCRIBE, "")

    # SUB to drone-fc for battery voltage telemetry
    telem_sub = zmq_context.socket(zmq.SUB)
    telem_sub.setsockopt(zmq.CONFLATE, 1)
    telem_sub.connect("tcp://127.0.0.1:5557")
    telem_sub.setsockopt_string(zmq.SUBSCRIBE, "")

    shm_name = "drone_sensor_data"
    shm_size = SENSOR_SHM_BYTES
    
    hb_shm_name = "system_heartbeats"
    hb_shm_size = 3 * 8

    # Try to connect to SHM, if not exists, use zeros
    sensor_data = np.zeros(SENSOR_SHM_FLOATS, dtype=np.float64)
    heartbeats = np.zeros(3, dtype=np.float64)
    rc_commands = [1000, 1000, 1000, 1000, 1000, 1000]
    battery_vbat = None
    battery_ts = 0.0

    # Save terminal settings to restore later
    old_settings = termios.tcgetattr(sys.stdin)
    
    try:
        # Set terminal to raw mode to capture single key presses
        tty.setcbreak(sys.stdin.fileno())
        
        # Initial publish
        publish_mode_cmd(pub_socket)
        
        # Start keyboard thread
        kb_thread = threading.Thread(target=keyboard_listener, args=(pub_socket,), daemon=True)
        kb_thread.start()
        
        with Live(generate_dashboard(sensor_data, heartbeats, current_mode, rc_commands, desired_shift_z, desired_shift_x, desired_shift_y), console=console, screen=True, refresh_per_second=10) as live:
            shm_mgr = None
            hb_shm_mgr = None
            try:
                global shutting_down
                while not shutting_down:
                    # 1. Non-blocking read RC commands and FC battery telemetry
                    try:
                        new_rc = rc_sub.recv_pyobj(flags=zmq.NOBLOCK)
                        if new_rc:
                            rc_commands = new_rc
                    except zmq.Again:
                        pass

                    try:
                        telem_msg = telem_sub.recv_string(flags=zmq.NOBLOCK)
                        telem_data = json.loads(telem_msg)
                        if "vbat" in telem_data:
                            battery_vbat = float(telem_data["vbat"])
                            battery_ts = float(telem_data.get("ts", time.time()))
                    except (zmq.Again, Exception):
                        pass

                    # 2. Always try to connect if we don't have a manager
                    if shm_mgr is None:
                        try:
                            shm_mgr = SharedMemoryManager(shm_name, shm_size, create=False)
                        except Exception:
                            shm_mgr = None
                    
                    if shm_mgr:
                        try:
                            sensor_data = shm_mgr.read_array(np.float64, (SENSOR_SHM_FLOATS,))
                        except Exception:
                            if shm_mgr:
                                shm_mgr.close()
                            shm_mgr = None 

                    if hb_shm_mgr is None:
                        try:
                            hb_shm_mgr = SharedMemoryManager(hb_shm_name, hb_shm_size, create=False)
                        except Exception:
                            hb_shm_mgr = None
                    
                    if hb_shm_mgr:
                        try:
                            heartbeats = hb_shm_mgr.read_array(np.float64, (3,))
                            # If heartbeats are stale, the service might have restarted and recreated the SHM.
                            # We force a reconnect after a short grace period (2.0s).
                            if heartbeats[0] > 0 and (time.time() - heartbeats[0]) > 2.0:
                                hb_shm_mgr.close()
                                hb_shm_mgr = None
                                if shm_mgr:
                                    shm_mgr.close()
                                    shm_mgr = None
                        except Exception:
                            if hb_shm_mgr:
                                hb_shm_mgr.close()
                            hb_shm_mgr = None
                    
                    battery_status = evaluate_battery_status(battery_vbat, battery_ts)
                    with mode_lock:
                        live.update(generate_dashboard(sensor_data, heartbeats, current_mode, rc_commands, desired_shift_z, desired_shift_x, desired_shift_y, battery_status=battery_status))
                    time.sleep(0.1)
                
                # Show shutdown message
                with mode_lock:
                    live.update(generate_dashboard(sensor_data, heartbeats, current_mode, rc_commands, desired_shift_z, desired_shift_x, desired_shift_y, is_exiting=True))
                time.sleep(0.8)
            finally:
                if shm_mgr:
                    shm_mgr.close()
                if hb_shm_mgr:
                    hb_shm_mgr.close()
    except Exception as e:
        console.print(f"[bold red]Error:[/] {e}")
    finally:
        # Restore terminal settings
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        pub_socket.close()
        rc_sub.close()
        telem_sub.close()
        zmq_context.term()
    
    console.print("[bold green]Dashboard exited gracefully.[/]")

if __name__ == "__main__":
    main()
