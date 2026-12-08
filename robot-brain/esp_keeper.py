import fcntl, struct, os, time, glob, subprocess

TIOCMGET = 0x5415
TIOCMSET = 0x5416
DTR = 0x4
RTS = 0x2

# Never touch these USB vendors (they are not boards we want to reset, e.g.
# the FTDI 0403 attached to the ESP32-CAM which must stay running).
SKIP_VENDORS = {"0403"}


def set_lines(fd, dtr, rts):
    v = struct.unpack('i', fcntl.ioctl(fd, TIOCMGET, struct.pack('i', 0)))[0]
    v = (v | DTR) if dtr else (v & ~DTR)
    v = (v | RTS) if rts else (v & ~RTS)
    fcntl.ioctl(fd, TIOCMSET, struct.pack('i', v))


def hold(fd):
    set_lines(fd, False, False)


def boot_board(fd):
    # brief reset pulse then release -> board boots the app firmware
    set_lines(fd, True, True)
    time.sleep(0.15)
    set_lines(fd, False, False)
    time.sleep(0.3)
    set_lines(fd, False, False)


def vendor_of(port):
    try:
        base = os.path.realpath("/sys/class/tty/%s/device" % os.path.basename(port))
        d = base
        for _ in range(5):
            vf = os.path.join(d, "idVendor")
            if os.path.exists(vf):
                return open(vf).read().strip()
            d = os.path.dirname(d)
    except Exception:
        pass
    return ""


def main():
    held = {}
    while True:
        ports = sorted(glob.glob('/dev/ttyUSB*'))
        # release lines on ports that vanished
        for p in list(held):
            if p not in ports:
                held.pop(p, None)
        for p in ports:
            if vendor_of(p) in SKIP_VENDORS:
                continue            # e.g. FTDI (ESP32-CAM): never reset
            try:
                if p not in held:
                    fd = os.open(p, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                    subprocess.run(['stty', '-F', p, '115200', 'raw', '-echo'],
                                   stderr=subprocess.DEVNULL)
                    boot_board(fd)
                    held[p] = fd
                else:
                    hold(held[p])  # keep released in case someone re-asserted
            except Exception:
                continue
        time.sleep(4)


if __name__ == '__main__':
    main()
