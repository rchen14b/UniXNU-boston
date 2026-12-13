#!/usr/bin/env python3
"""Send commands to boston's USB debug terminal and print the replies (appended to $BOSTON_USB_LOG, default boston-usb.log).

Only /dev/cu.usbmodemBOSTONDBG* is opened (the kernel's CDC-ACM port, package/UsbDebugCdc.cpp), never the phone's other
USB serial ports. Example: tools/boston-usb.py status dmesg   (WAIT=seconds per command, default 3)
"""
import os, sys, termios, time, select, glob
ports = sorted(glob.glob('/dev/cu.usbmodemBOSTONDBG*'))
if not ports:
    sys.exit('no /dev/cu.usbmodemBOSTONDBG* port')
fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd); a[0] = 0; a[1] = 0; a[3] = 0; a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
termios.tcsetattr(fd, termios.TCSANOW, a)
log = open(os.environ.get('BOSTON_USB_LOG', 'boston-usb.log'), 'ab')
wait = float(os.environ.get('WAIT', '3'))
for cmd in sys.argv[1:]:
    os.write(fd, cmd.encode() + b'\r\n')
    end, out = time.time() + wait, b''
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.2)
        if r:
            try:
                c = os.read(fd, 65536)
            except BlockingIOError:
                continue
            out += c; end = max(end, time.time() + 0.6)
    log.write(b'\n>>> ' + cmd.encode() + b'\n' + out); log.flush()
    sys.stdout.write(f'>>> {cmd}\n' + out.decode(errors='replace') + '\n')
os.close(fd)
