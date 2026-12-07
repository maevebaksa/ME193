# ================= USER SETTINGS =================
SERVO_IDS = [2, 8]          # Motor 1, Motor 2
PORT = "COM11"               # "auto" or e.g. "COM3"

MOVE_TIME_MS = 500
TELEMETRY_RATE = 1.0

SAFE_POSITIONS = [120, 120] # Used if either servo disconnects
SAFE_MOVE_TIME_MS = 300
DISCONNECT_BUFFER = 1.0      # seconds before safe mode triggers
# ================================================

import time
import threading
import msvcrt
from serial.tools import list_ports
from lx16a import LX16A


def find_port():
    if PORT != "auto":
        return PORT

    ports = list(list_ports.comports())
    if not ports:
        raise RuntimeError("No serial/COM ports found")

    print("Available ports:")
    for p in ports:
        print(f"  {p.device} - {p.description}")

    for p in ports:
        d = (p.description or "").lower()
        if "usb" in d or "serial" in d or "ch340" in d or "cp210" in d:
            print(f"Auto-selected: {p.device}")
            return p.device

    print(f"Auto-selected: {ports[0].device}")
    return ports[0].device


def autodetect(max_id=30):
    print("\nScanning servo IDs...")
    found = []

    for servo_id in range(max_id + 1):
        try:
            LX16A(servo_id).get_physical_angle()
            found.append(servo_id)
            print(f"  Found servo ID {servo_id}")
        except Exception:
            pass

    print("Detected:", found or "none")
    return found


port = find_port()
print(f"Connecting to {port}")
LX16A.initialize(port, timeout=0.05)

servos = []

for servo_id in SERVO_IDS:
    try:
        servo = LX16A(servo_id)
        servo.enable_torque()
        servo.servo_mode()
        servo.get_physical_angle()
        servos.append(servo)
        print(f"Servo {servo_id}: OK")
    except Exception as e:
        servos.append(None)
        print(f"WARNING: Servo {servo_id} unavailable: {e}")


safe_active = False
disconnect_since = None
typed_buffer = ""
print_lock = threading.Lock()


def redraw_prompt():
    print("> " + typed_buffer, end="", flush=True)


def go_safe():
    global safe_active

    if safe_active:
        return

    safe_active = True

    with print_lock:
        print("\r" + " " * 120 + "\r", end="")
        print("!!! SERVO DISCONNECT - GOING TO SAFE POSITION !!!")

        for servo_id, servo, angle in zip(SERVO_IDS, servos, SAFE_POSITIONS):
            if servo is None:
                continue
            try:
                servo.move(angle, time=SAFE_MOVE_TIME_MS)
                print(f"Servo {servo_id} -> SAFE {angle} deg")
            except Exception as e:
                print(f"Servo {servo_id}: safe move failed: {e}")

        redraw_prompt()


def telemetry():
    global safe_active, disconnect_since

    while True:
        output = []
        disconnected = False

        for servo_id, servo in zip(SERVO_IDS, servos):
            if servo is None:
                output.append(f"ID {servo_id}: DISCONNECTED")
                disconnected = True
                continue

            try:
                pos = servo.get_physical_angle()
                temp = servo.get_temp()
                volts = servo.get_vin() / 1000

                output.append(
                    f"ID {servo_id}: {pos:6.1f} deg  {temp:2d} C  {volts:.2f} V"
                )
            except Exception:
                output.append(f"ID {servo_id}: *** DISCONNECTED ***")
                disconnected = True

        if disconnected:
            if disconnect_since is None:
                disconnect_since = time.monotonic()

            elapsed = time.monotonic() - disconnect_since

            if elapsed >= DISCONNECT_BUFFER:
                go_safe()
            else:
                remaining = DISCONNECT_BUFFER - elapsed
                output.append(f"disconnect buffer: {remaining:.1f}s")
        else:
            disconnect_since = None
            safe_active = False

        with print_lock:
            print("\r" + " " * 160 + "\r", end="")
            print("[TELEMETRY] " + " | ".join(output))
            redraw_prompt()

        time.sleep(TELEMETRY_RATE)


def run_command(command):
    global safe_active

    command = command.strip().lower()
    if not command:
        return True

    if command in ("quit", "exit", "q"):
        return False

    if command == "detect":
        autodetect()
        return True

    if command == "safe":
        safe_active = False
        go_safe()
        return True

    try:
        values = [float(x.strip()) for x in command.split(",")]
    except ValueError:
        print("Use: angle1,angle2   Example: 240,240")
        return True

    if len(values) != len(servos):
        print(f"Enter {len(servos)} positions, e.g. 120,120")
        return True

    for servo_id, servo, angle in zip(SERVO_IDS, servos, values):
        if not 0 <= angle <= 240:
            print(f"Servo {servo_id}: angle must be 0-240")
            continue

        if servo is None:
            print(f"WARNING: Servo {servo_id} is disconnected")
            continue

        try:
            servo.move(angle, time=MOVE_TIME_MS)
        except Exception as e:
            print(f"WARNING: Servo {servo_id} command failed: {e}")
            go_safe()

    return True


print("""
Commands:
  120,180       Set motor 1 = 120 deg, motor 2 = 180 deg
  240,240       Set both motors to 240 deg
  detect        Scan servo IDs
  safe          Manually go to safe positions
  quit          Exit
""")

threading.Thread(target=telemetry, daemon=True).start()

redraw_prompt()

running = True

while running:
    if not msvcrt.kbhit():
        time.sleep(0.01)
        continue

    ch = msvcrt.getwch()

    with print_lock:
        if ch in ("\r", "\n"):
            command = typed_buffer
            typed_buffer = ""

            print()
            running = run_command(command)

            if running:
                redraw_prompt()

        elif ch == "\b":
            if typed_buffer:
                typed_buffer = typed_buffer[:-1]
                print("\b \b", end="", flush=True)

        elif ch == "\x03":
            running = False

        elif ch.isprintable():
            typed_buffer += ch
            print(ch, end="", flush=True)

print("\nExiting.")
