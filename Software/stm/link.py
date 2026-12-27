"""
Serial link to the Teensy: one reader thread, command send with reply matching.
Adapted from Link in Development/characterisation/electrical/scripts/noise_xtalk_host.py.
"""

import sys
import threading
import time

from . import protocol as P

try:
    import serial
except ImportError:                       # the simulator works without pyserial
    serial = None


class FirmwareError(RuntimeError):
    pass


class SafetyError(RuntimeError):
    """A command was refused by the host-side limit check (not sent)."""


def dispatch(state, msg):
    """Hand a parsed telemetry / pixel / event / status / fault message to the state."""
    if isinstance(msg, P.Telemetry):
        state.add_telemetry(msg)
    elif isinstance(msg, P.Pixel):
        state.add_pixel(msg)
    elif isinstance(msg, P.Event):
        state.add_event(msg)
    elif isinstance(msg, P.Status):
        state.set_status(msg)
    elif isinstance(msg, P.Fault):
        state.set_fault(msg.text)
    else:
        return False
    return True


class Link(threading.Thread):
    def __init__(self, port, state, baud=115200, sim_kwargs=None):
        super().__init__(daemon=True)
        self.state = state
        self.port_name = port
        if str(port).upper() == "SIM":
            from .sim import SimTeensy
            self.ser = SimTeensy(**(sim_kwargs or {}))
        else:
            if serial is None:
                raise RuntimeError("pip install pyserial")
            self.ser = serial.Serial(port, baud, timeout=0.2)
        self.write_lock = threading.Lock()
        self.cmd_lock = threading.Lock()
        self.reply_evt = threading.Event()
        self.reply = None
        self._want = None                 # verb of the command we are waiting for
        self.running = True
        self.backlog = 0
        self.max_backlog = 0
        self.verbose = False              # print every info line to stdout
        self.bad_lines = 0

    # ------------------------------------------------------------ reader
    def run(self):
        buf = b""
        while self.running:
            try:
                n = self.ser.in_waiting
                chunk = self.ser.read(min(max(n, 1), 1 << 16))
                self.backlog = self.ser.in_waiting
                self.max_backlog = max(self.max_backlog, self.backlog)
            except Exception as exc:
                print(f"serial error: {exc}", file=sys.stderr)
                self.state.add_log(f"serial error: {exc}")
                self.running = False
                return
            if not chunk:
                continue
            buf += chunk
            if b"\n" not in chunk:
                continue
            lines = buf.split(b"\n")
            buf = lines.pop()
            for raw in lines:
                self.handle_line(raw.decode("ascii", "ignore"))

    def handle_line(self, text):
        msg = P.parse_line(text)
        if msg is None:
            if text.strip():
                self.bad_lines += 1
            return
        st = self.state
        if isinstance(msg, P.Reply):
            st.add_log(("ok " if msg.ok else "! ") + msg.text)
            if (not msg.ok) or self._want is None or msg.text.split()[:1] == [self._want]:
                self.reply = msg
                self.reply_evt.set()
        elif isinstance(msg, P.Info):
            st.add_log(msg.text)
            if self.verbose:
                print(f"  {msg.text}")
        else:
            dispatch(st, msg)

    # ------------------------------------------------------------ commands
    def send_now(self, text):
        """Write a line without waiting for a reply or taking the command lock.
        Used for retract, which must never wait behind another command."""
        with self.write_lock:
            self.ser.write((text + "\n").encode("ascii"))

    def _send_wait(self, text, timeout):
        verb = text.split()[0].lower() if text.split() else ""
        with self.cmd_lock:
            self.reply_evt.clear()
            self.reply = None
            self._want = verb
            try:
                self.send_now(text)
                t0 = time.time()
                while not self.reply_evt.wait(0.1):
                    el = time.time() - t0
                    if (el > timeout and self.backlog < 4096) or el > 120:
                        raise FirmwareError(f"no reply to '{text}' after {el:.0f} s "
                                            f"(host backlog {self.backlog} bytes)")
                return self.reply
            finally:
                self._want = None

    def precheck(self, text):
        """Host-side mirror of the firmware limits. Raises SafetyError, sends nothing."""
        p = text.split()
        if not p:
            return
        verb = p[0].lower()
        tel = self.state.last_T
        x, y, z = (tel.x, tel.y, tel.z) if tel else (0.0, 0.0, 0.0)
        bias = 0.0
        try:
            if verb == "dc" and len(p) >= 3:
                ch, v = p[1].upper(), float(p[2])
                if ch == "X":
                    x = v
                elif ch == "Y":
                    y = v
                elif ch == "Z":
                    z = v
                elif ch == "B":
                    bias = v
                else:
                    return
            elif verb == "bias" and len(p) >= 2:
                bias = float(p[1])
            else:
                return
        except ValueError:
            raise SafetyError(f"host refused '{text}': could not parse")
        bad = P.check_move(x, y, z, bias)
        if bad:
            raise SafetyError(f"host refused '{text}': " + "; ".join(bad))

    def cmd(self, text, timeout=5.0, check=True):
        """Send a command and wait for '# ok <verb>' or '! <reason>'.
        Returns the Reply; raises FirmwareError on a refusal if check is True."""
        self.precheck(text)
        rep = self._send_wait(text, timeout)
        if not rep.ok and check:
            raise FirmwareError(f"'{text}' refused: {rep.text}")
        return rep

    def close(self):
        self.running = False
        time.sleep(0.2)
        try:
            self.ser.close()
        except Exception:
            pass
