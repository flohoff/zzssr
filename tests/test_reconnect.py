"""Run the program against a simulated receiver on a pseudo terminal and break
the connection in the ways that happen in practice.

usage: test_reconnect.py zzssr
"""

import os
import pty
import select
import socket
import subprocess
import sys
import tempfile
import time
import tty

VERSION = (b'#VERSIONA,96,GPS,FINE,2447,1,0,0,18,1;"UM980","R4.10Build1",'
           b'"X","-","0","2024/04/03"*00000000\r\n')


def gga():
    body = "GNGGA,%s.00,5000.0,N,01000.0,E,1,12,0.7,100.0,M,47.0,M,," % (
        time.strftime("%H%M%S", time.gmtime()))
    check = 0
    for c in body:
        check ^= ord(c)
    return ("$%s*%02X\r\n" % (body, check)).encode()


class Receiver:
    """The far end of a serial line, reachable under a fixed name."""

    def __init__(self, link):
        self.link = link
        self.master = None
        self.commands = []
        self.pending = b""
        self.answers = True   # reply to commands
        self.talks = True     # send position reports

    def plug(self):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        os.symlink(os.ttyname(slave), self.link)
        self.slave = slave
        self.commands = []
        self.pending = b""

    def unplug(self):
        os.unlink(self.link)
        os.close(self.slave)
        os.close(self.master)
        self.master = None

    def run(self, seconds, until=None):
        """Behave like a receiver; stop early when `until` becomes true."""
        end = time.time() + seconds
        report = 0
        while time.time() < end:
            if until and until():
                return True
            if self.master is None:
                time.sleep(0.05)
                continue
            if self.talks and time.time() >= report:
                os.write(self.master, gga())
                report = time.time() + 0.5
            if select.select([self.master], [], [], 0.05)[0]:
                self.pending += os.read(self.master, 4096)
                while b"\r\n" in self.pending:
                    line, self.pending = self.pending.split(b"\r\n", 1)
                    self.handle(line)
        return bool(until and until())

    def handle(self, line):
        text = line.decode("ascii", "replace")
        if not text or not text.isprintable():
            return
        self.commands.append(text)
        if not self.answers:
            return
        if text.endswith("VERSIONA"):
            os.write(self.master, VERSION)
        elif text.endswith(("GPGGA 0.1", "UNLOG GNGGA")):
            command = "GPGGA 0.1" if "GPGGA" in text else "UNLOG GNGGA"
            os.write(self.master,
                     ("$command,%s,response: OK*00\r\n" % command).encode())

    def configured(self):
        return any(c.endswith("UNLOG GNGGA") for c in self.commands)


def frame(payload):
    """An RTCM 3 frame."""
    data = bytes((0xD3, 0, len(payload))) + payload
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return data + crc.to_bytes(3, "big")


def serial_dab(program, work, antex):
    """Corrections from a serial port, RTCM frames between text lines."""
    link, log = os.path.join(work, "dabtty"), os.path.join(work, "dablog")
    dab = Receiver(link)
    dab.talks = False
    dab.plug()
    process = subprocess.Popen([
        program, "--antex", antex, "--ref-datum", "ITRF20", "--dab", link,
        "--receiver", os.path.join(work, "none"), "--status", "1",
        "--log-file", log
    ])

    def expect(what, text):
        end = time.time() + 15
        while time.time() < end:
            if os.path.exists(log):
                with open(log) as f:
                    if text in f.read():
                        print("ok:", what)
                        return
            if dab.master is not None:
                os.write(dab.master, b"tuned 5C\r\n" + gga() +
                         frame(b"\x3e\xd0\x00\x00") + b"snr 12\r\n")
            time.sleep(0.2)
        with open(log) as f:
            raise AssertionError("%s did not happen\n%s" % (what, f.read()))

    try:
        expect("serial DAB opened", "dab: opened " + link)
        expect("frames between text lines", "dab: data arriving")
        dab.unplug()
        expect("loss of serial DAB noticed", "dab: connection lost")
        dab.plug()
        end = time.time() + 10
        while time.time() < end:
            with open(log) as f:
                if f.read().count("dab: opened") == 2:
                    break
            time.sleep(0.2)
        else:
            raise AssertionError("serial DAB not reopened")
        print("ok: serial DAB reopened")
    finally:
        process.terminate()
        code = process.wait(10)
    assert code == 0, "exit code %d" % code


def default_dab(program, work, antex):
    """The default socket follows the service's runtime directory."""
    log = os.path.join(work, "runlog")
    process = subprocess.Popen([
        program, "--antex", antex, "--ref-datum", "ITRF20", "--receiver",
        os.path.join(work, "none"), "--log-file", log
    ], env={**os.environ, "RUNTIME_DIRECTORY": work + ":/nonexistent"})
    socket_path = os.path.join(work, "sapos-dab")
    try:
        end = time.time() + 10
        while not os.path.exists(socket_path):
            assert time.time() < end, "no socket in the runtime directory"
            time.sleep(0.1)
        print("ok: socket in the runtime directory")
    finally:
        process.terminate()
        code = process.wait(10)
    assert code == 0, "exit code %d" % code


def main():
    program = sys.argv[1]
    with tempfile.TemporaryDirectory() as work:
        link, log = os.path.join(work, "tty"), os.path.join(work, "log")
        antex = os.path.join(work, "antex")
        # one satellite antenna is all the program needs to start
        with open(antex, "w") as f:
            for content, label in (
                    ("", "START OF ANTENNA"),
                    ("BLOCK               G05", "TYPE / SERIAL NO"),
                    ("", "END OF ANTENNA")):
                f.write("%-60s%s\n" % (content, label))
        default_dab(program, work, antex)
        serial_dab(program, work, antex)
        dab = os.path.join(work, "dab")
        receiver = Receiver(link)
        process = subprocess.Popen([
            program, "--antex", antex, "--ref-datum", "ITRF20",
            "--dab", "unix:" + dab,
            "--receiver", link, "--rate", "10", "--status", "1",
            "--log-file", log
        ])

        def logged():
            try:
                with open(log) as f:
                    return f.read()
            except FileNotFoundError:
                return ""

        def expect(what, condition, seconds):
            if not receiver.run(seconds, condition):
                raise AssertionError("%s did not happen\n%s" %
                                     (what, logged()[-4000:]))
            print("ok:", what)

        def count(text):
            return logged().count(text)

        try:
            # not there at start
            expect("missing device is reported",
                   lambda: "No such file" in logged(), 10)
            receiver.plug()
            expect("setup after first plug", receiver.configured, 10)

            for round_ in (1, 2):
                receiver.unplug()
                expect("loss %d noticed" % round_,
                       lambda: count("connection lost") == round_, 10)
                receiver.run(3)
                assert process.poll() is None, "program ended"
                receiver.plug()
                expect("setup after replug %d" % round_, receiver.configured,
                       10)
                time.sleep(0)
                expect("positions again %d" % round_,
                       lambda: logged().rfind("status: receiver  ok") >
                       logged().rfind("connection lost"), 10)

            # replugged, but the receiver needs a while to boot
            receiver.unplug()
            receiver.answers = receiver.talks = False
            receiver.run(1)
            receiver.plug()
            receiver.run(8)
            receiver.answers = receiver.talks = True
            receiver.commands = []
            expect("setup of a slowly booting receiver", receiver.configured,
                   25)

            # the receiver restarts while the line stays up
            receiver.talks = False
            receiver.run(5)
            receiver.commands = []
            receiver.talks = True
            expect("setup after a restart", receiver.configured, 10)

            # a link that goes silent without any error is reopened
            receiver.talks = False
            expect("silent link reopened",
                   lambda: "no data, reopening" in logged(), 25)
            receiver.talks = True
            receiver.commands = []
            expect("setup after silence", receiver.configured, 25)

            # the correction input was served throughout
            sender = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            sender.connect(dab)
            sender.close()
        finally:
            process.terminate()
            code = process.wait(10)
        assert code == 0, "exit code %d" % code


if __name__ == "__main__":
    main()
