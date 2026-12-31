#!/usr/bin/env python3
# DashKit link: USB serial to the DashKit's ESP32, for DashPilot / CanPilot / CANLens (nothing goes on CAN).
#  - to the DashKit: openpilot state at 10 Hz as COMMA_status "C,1,7f0,<hex>" (byte 0: bit 0 active, bit 2 lane change,
#    bit 3 MADS active; byte 1: set speed km/h), plus party-bus (bus 2) and Autopilot-side (bus 3) frames, each id <= 4 Hz
#  - from the DashKit: its chassis bus as candump lines to TCP 62401 clients (CanPilot shows it as can3), and the chassis
#    frames card uses (DAS_lanes, DAS_carLog, ...) as "F,<id>,<hex>" lines into the FIFO FRAMES
#  - DashKit firmware installs from CANLens on TCP 62402, token-checked and only while offroad, see ota()
#  - every 10 min: delete camera video (keeping rlogs/qlogs and bookmarks) that is over a day old while parked, and the
#    oldest of the rest, driving too, until LOW_FREE of the log drive is free. What still has to go to GitHub stays longest
import contextlib
import ctypes
import gc
import glob
import hashlib
import hmac
import os
import re
import select
import signal
import socket
import stat
import subprocess
import termios
import time
import tty
from pathlib import Path

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.hardware.hw import Paths
from openpilot.common.hardware.usb import read
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import MIN_DATE, system_time_valid
from openpilot.sunnypilot.system import github_uploader
from openpilot.system.loggerd.deleter import get_preserved_segments
from openpilot.system.loggerd.uploader import listdir_by_creation

FRAMES = '/tmp/dashkit_f'  # opendbc's Tesla carstate_ext DASHKIT_FIFO reads it
PORTS = '/sys/class/tty/ttyACM*'  # not /dev/serial/by-id: AGNOS has no udev to make those links
USB_ID = ('303a', '1001')  # the ESP32's own USB serial port
MIN_GAP = 0.25
VIDEO = os.path.join(Paths.log_root(), '*', '[def]camera.hevc')
LOW_FREE = 0.20
SERVE = 62401
MAX_CLIENTS = 4  # one more takes the place of the oldest, so a phone that reconnects always gets in
OTA_SERVE = 62402
TOKEN = '/data/tools/dashkit-ota-token'
PAUSE = '/tmp/dashkit_ota'
PAUSE_MAX = 180.0  # a pause older than this (an install that died) is ignored
SLOT = 0x200000  # the DashKit's ota_0 / ota_1 size
CHECK_WAIT = 180.0  # how long the DashKit may take to answer after the last chunk
CHUNK = 512  # image bytes per "K" (firmware USB_CHUNK: half its USB buffer)
BOOT_WAIT = 20.0  # after an install's restart: how long to wait for the DashKit's boot line, to relay it
REQUEST_WAIT = 2.0  # for an install's whole request line: the reader waits on it
IMAGE_WAIT = 60.0  # for the whole image
RESTART_WAIT = 5.0  # before a job that died is started again
LOCKOUT = 30.0  # no install after a wrong token, so one can't be guessed quickly
LANE_CHANGING = (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)
# DashKit lines -> CanPilot's bus: what it receives on its bus 0 (chassis) is can3; what it sent ("E": its controllers
# don't hear their own) on bus 0 / 1 is can131 / can132 (128 + bus, beside the comma's own 128-130). Its bus 1 (vehicle)
# isn't passed on: the comma's harness hears it.
FRAME = re.compile(rb'^(A,0|E,0|E,1),([0-9a-f]+),([0-9a-f]*)\r?$', re.M)
CANPILOT_BUS = {b'A,0': b'3', b'E,0': b'131', b'E,1': b'132'}
# its metrics ("M"), build ("V") and log ("G", "g" continues a line), as "diag dashkit <line>" (candump readers skip them)
STATUS = re.compile(rb'^([MVGg],[^\r\n]*)\r?$', re.M)
# the chassis frames card uses ("F": older firmware's form of the same frames)
TAP = re.compile(rb'^(?:A,0|F),(239|5d9|247|2f8|34b),([0-9a-f]*)\r?$', re.M)


def paused():
  try:
    return time.time() - os.path.getmtime(PAUSE) < PAUSE_MAX  # noqa: TID251  (file mtimes are wall clock)
  except OSError:
    return False


def find_port():
  for port in map(Path, sorted(glob.glob(PORTS))):
    usb = port / 'device' / '..'
    if (read(usb / 'idVendor'), read(usb / 'idProduct')) == USB_ID:
      return f'/dev/{port.name}'
  return ''


def open_port(port, flags):
  # the DashKit's serial port, ready to use; OSError when it isn't there or goes away meanwhile
  # raw: no echo back to the DashKit, no line-at-a-time reads (TCSANOW: never waits on the port); no HUPCL, so closing the
  # port never drops DTR/RTS (the ESP32-S3's USB-serial resets only on RTS without DTR, but a close shouldn't even try)
  flags |= os.O_NOCTTY
  try:
    fd = os.open(port, flags)
  except PermissionError:  # without udev a new port is root's
    subprocess.run(['sudo', '-n', 'chown', str(os.getuid()), port])
    fd = os.open(port, flags)
  try:
    a = termios.tcgetattr(fd)
    tty.cfmakeraw(a)
    a[2] &= ~termios.HUPCL
    termios.tcsetattr(fd, termios.TCSANOW, a)
  except termios.error as e:  # not an OSError
    os.close(fd)
    raise OSError(*e.args) from e
  return fd


def boot_line(until):
  # The DashKit's boot line after an install's restart, or None. It logs to USB only while a host talks to it
  # ("L,1", or the comma status lines the sender's writes carry, paused during an install) and logs its boot line
  # again whenever one starts talking: "L,1" once a second until it comes.
  fd, buf, asked = None, b'', 0.0
  try:
    while time.monotonic() < until:
      if fd is None:
        try:
          fd = open_port(find_port(), os.O_RDWR | os.O_NONBLOCK)  # a new number: the old one is still open
        except OSError:  # not back yet
          time.sleep(0.5)
          continue
      try:
        if time.monotonic() - asked >= 1.0:
          asked = time.monotonic()
          try:
            os.write(fd, b'L,1\n')
          except BlockingIOError:
            pass
        if not select.select([fd], [], [], 0.5)[0]:
          continue
        b = os.read(fd, 4096)
        if not b:
          raise OSError('port gone')
      except OSError:
        os.close(fd)
        fd = None
        continue
      *lines, buf = (buf + b).split(b'\n')
      buf = buf[-512:]
      for line in lines:
        line = line.rstrip(b'\r')
        if line[:2] in (b'G,', b'g,') and b'boot: reset=' in line:
          return line[2:].decode(errors='replace')
    return None
  finally:
    if fd is not None:
      os.close(fd)


def put(w, data, until):
  while data:
    if not select.select([], [w], [], max(0.0, until - time.monotonic()))[1]:
      raise OSError('the DashKit stopped taking the image')
    try:
      data = data[os.write(w, data):]
    except BlockingIOError:
      pass


def take(conn, n, until, line=False):
  # up to n bytes by the deadline; with line, no further than the read that brings a newline
  parts = []
  while n > 0 and select.select([conn], [], [], max(0.0, until - time.monotonic()))[0]:
    try:
      b = conn.recv(n)
    except OSError:
      break
    if not b:
      break
    parts.append(b)
    n -= len(b)
    if line and b'\n' in b:
      break
  return b''.join(parts)


refused_t = -LOCKOUT  # when the reader last got a wrong token


def onroad():
  return not Params().get_bool("IsOffroad")


def ota(conn, port, rfd):
  # one install, on the reader's own port and its fd; the 62401 stream waits meanwhile
  def say(text):
    try:
      conn.sendall(text.encode() + b'\n')
    except OSError:
      pass  # a client that left doesn't stop an install under way

  global refused_t
  try:
    conn.settimeout(30)
    # these two never wait for the client, so it can't hold the reader
    why = 'no installs while the car is on' if onroad() else \
          f'wait {LOCKOUT:.0f} s after a wrong token' if time.monotonic() - refused_t < LOCKOUT else None
    if why:
      take(conn, 300, 0.0)  # what it already sent: closing with that unread can cost it the answer
      return say(f'R {why}')
    head, _, image = take(conn, 300, time.monotonic() + REQUEST_WAIT, line=True).partition(b'\n')
    head = head.split()
    if len(head) != 4 or head[0] != b'OTA' or not head[1].isdigit():
      return say('R not an install request')
    size, digest, token = int(head[1]), head[2].decode().lower(), head[3]
    try:
      with open(TOKEN, 'rb') as t:
        want = t.read().strip()
    except OSError:
      return say(f'R no install token on the comma ({TOKEN})')
    if not want or not hmac.compare_digest(token, want):
      refused_t = time.monotonic()
      cloudlog.warning(f"dashkitd: install with a wrong token from {conn.getpeername()}")
      return say('R wrong install token')
    if not 0 < size <= SLOT:
      return say(f'R the image must be 1 byte to {SLOT} bytes')
    say('S')  # only now the image: a refusal above reaches a client that isn't still sending
    image += take(conn, size - len(image), time.monotonic() + IMAGE_WAIT)
    if len(image) != size:
      return say('R the image came in short')
    if hashlib.sha256(image).hexdigest() != digest:
      return say("R the image doesn't match its sha256")
    if image[0] != 0xE9:
      return say("R that isn't an ESP32 app image")
    if onroad():
      return say('R the car was switched on')
    open(PAUSE, 'w').close()
    w = None
    try:
      time.sleep(1.0)  # the sender sees the pause within ~0.35 s; its last line goes out whole first
      w = open_port(port, os.O_WRONLY | os.O_NONBLOCK)
      until = time.monotonic() + 30
      put(w, b'O,%d\n' % size, until)
      sent, told, buf = 0, 0, b''
      while time.monotonic() < until:
        os.utime(PAUSE)  # the check may take minutes: the sender's writes stay off meanwhile
        if not select.select([rfd], [], [], 0.5)[0]:
          continue
        try:
          b = os.read(rfd, 65536)
        except OSError:
          b = b''
        if not b:  # its USB port went away: it restarted
          if sent < size:
            return say(f'O,error the DashKit restarted during the upload ({sent} of {size} bytes)')
          line = boot_line(time.monotonic() + BOOT_WAIT)  # its reset reason and slots, for the installer
          if line:
            say('L ' + line)
          return say('O,restarted')
        *lines, buf = (buf + b).split(b'\n')
        buf = buf[-256:]
        for line in lines:
          line = line.rstrip(b'\r')
          if line.startswith(b'O,'):
            return say(line.decode(errors='replace'))
          if line[:2] in (b'G,', b'g,'):
            say('L ' + line[2:].decode(errors='replace'))
            continue
          if line != b'K' or sent >= size:
            continue
          n = min(CHUNK, size - sent)
          try:
            put(w, image[sent:sent + n], time.monotonic() + 30)
          except OSError as e:
            return say(f'O,error the DashKit stopped taking the image at {sent} of {size} bytes: {e}')
          sent += n
          if sent == size or sent // 16384 != (sent - n) // 16384:
            say(f'B {sent} {size}')
            if sent < size and onroad():
              return say('O,error the car was switched on during the upload')
          if sent == size:
            say('W')
          until = time.monotonic() + (30 if sent < size else CHECK_WAIT)  # its check after the last chunk takes a while
          if sent * 100 // size >= told + 5:
            told = sent * 100 // size
            say(f'P {told}')
      if sent >= size:
        say(f'O,error no answer within {CHECK_WAIT:.0f} s after the whole image')
      else:
        say('O,error the DashKit stopped answering' if sent else "O,error no answer: this DashKit's firmware can't install over USB")
    finally:
      if w is not None:
        os.close(w)
      try:
        os.remove(PAUSE)
      except OSError:
        pass
  except (OSError, ValueError, UnicodeDecodeError) as e:
    say(f'R {e}')
  finally:
    conn.close()


def listener(port, backlog):
  s = socket.socket()
  s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  s.bind(('0.0.0.0', port))
  s.listen(backlog)
  s.setblocking(False)
  return s


def reader():
  with contextlib.suppress(OSError):
    os.remove(PAUSE)  # an install that died with the last run
  with contextlib.suppress(FileNotFoundError):
    if not stat.S_ISFIFO(os.stat(FRAMES).st_mode):  # a plain file there would keep old frames
      os.remove(FRAMES)
  with contextlib.suppress(FileExistsError):
    os.mkfifo(FRAMES)
  ff, ff_t = None, 0  # FRAMES, open while card reads it; when it was last tried
  server, installs = listener(SERVE, 4), listener(OTA_SERVE, 1)
  clients = []
  ask_t = 0
  ask = None  # kept open for the once-a-second "L,1": no open and close each time
  while True:
    try:
      port = find_port()  # once per connection: an install has to reach the board the reader is on
      fd = open_port(port, os.O_RDONLY)
    except OSError:
      time.sleep(1.0)
      continue
    buf = b''
    try:
      while True:
        ready = select.select([fd, installs, server], [], [], 1.0)[0]
        if server in ready:
          try:
            c, _ = server.accept()
            c.setblocking(False)
            c.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
            clients.append(c)
            if len(clients) > MAX_CLIENTS:
              clients.pop(0).close()
          except OSError:
            pass
        if installs in ready:
          try:
            conn, _ = installs.accept()
          except OSError:
            continue
          conn.setblocking(True)
          ota(conn, port, fd)
          buf = b''
          continue
        if fd not in ready:
          continue
        b = os.read(fd, 65536)
        if not b:
          break
        t = time.monotonic_ns()
        buf += b
        cut = buf.rfind(b'\n') + 1
        chunk, buf = buf[:cut], buf[cut:][-256:]
        if not chunk:
          continue
        if clients and t - ask_t > 1e9:
          ask_t = t
          try:
            if ask is None:
              ask = open_port(port, os.O_WRONLY | os.O_NONBLOCK)
            os.write(ask, b'L,1\n')
          except BlockingIOError:
            pass
          except OSError:
            if ask is not None:
              os.close(ask)
            ask = None
        if clients:
          ts = b'(%d.%06d)' % (t // 10**9, t // 1000 % 10**6)
          out = b''.join(b'%s can%s %s#%s\n' % (ts, CANPILOT_BUS[k], i, d) for k, i, d in FRAME.findall(chunk))
          out += b''.join(b'%s diag dashkit %s\n' % (ts, line) for line in STATUS.findall(chunk))
          for c in clients[:] if out else ():
            try:
              sent = c.send(out)
            except OSError:
              sent = -1
            if sent != len(out):  # gone, or behind: a cut line ends its stream
              c.close()
              clients.remove(c)
        if ff is None and t - ff_t > 1e9:
          ff_t = t
          with contextlib.suppress(OSError):
            ff = os.open(FRAMES, os.O_WRONLY | os.O_NONBLOCK)  # ENXIO until card has it open
        if ff is not None and (f := b''.join(b'F,%s,%s\n' % m.groups() for m in TAP.finditer(chunk))):
          try:
            os.write(ff, f)
          except BlockingIOError:
            pass
          except OSError:
            os.close(ff)
            ff = None
    except OSError:
      pass
    os.close(fd)
    if ask is not None:  # the port went away: a new one comes with it
      os.close(ask)
      ask = None
    time.sleep(1.0)


def clean_video(onroad):
  st = os.statvfs(Paths.log_root())
  short = (LOW_FREE * st.f_blocks - st.f_bavail) * st.f_frsize  # bytes missing for LOW_FREE free
  # parked, video over a day old goes too (not a file from before the clock was set)
  first, last = MIN_DATE.timestamp(), 0.0
  if not onroad and system_time_valid():
    last = time.time() - 86400  # noqa: TID251  (file mtimes are wall clock)
  if short <= 0 and not last:
    return
  # like loggerd's deleter: never a bookmarked segment (and the two before it) or one a process holds a lock on
  keep = get_preserved_segments(listdir_by_creation(Paths.log_root()))
  waiting = set(github_uploader.waiting(Params()))
  files = []
  for f in glob.glob(VIDEO):
    seg = os.path.dirname(f)
    try:
      if os.path.basename(seg) in keep or any(n.endswith('.lock') for n in os.listdir(seg)):
        continue
      st = os.stat(f)
      files.append((st.st_mtime, st.st_size, f))
    except OSError:
      pass
  files.sort()
  # what GitHub still has to get last, then oldest first; not the segment being written
  for t, size, f in sorted(files[:-3], key=lambda file: file[2] in waiting):
    if short <= 0 and (f in waiting or not first < t < last):
      continue
    try:
      os.remove(f)
      short -= size
    except OSError:
      pass


def cleaner():
  os.nice(10)
  time.sleep(60.0)  # at first the manager doesn't know yet whether the car is on
  while True:
    os.waitpid(spawn(lambda: clean_video(onroad())), 0)  # a process each time: loggerd's bookmark lookups are cached for good
    time.sleep(600.0)


def status_line(sm):
  # what stopped updating counts as off: the DashKit must not go on acting on the last state of a process that died
  active = sm.alive['selfdriveState'] and sm['selfdriveState'].active
  mads = sm.alive['selfdriveStateSP'] and sm['selfdriveStateSP'].mads.active
  lane_change = sm.alive['drivingModelData'] and sm['drivingModelData'].meta.laneChangeState in LANE_CHANGING
  v = sm['carState'].vCruiseCluster if sm.alive['carState'] else 0
  return b'C,1,7f0,%02x%02x000000000000\n' % (active | lane_change << 2 | mads << 3, round(v) if 0 < v < 255 else 0)


def sender():
  os.nice(10)
  can = messaging.sub_sock('can', timeout=100)
  sm = messaging.SubMaster(['selfdriveState', 'selfdriveStateSP', 'carState', 'drivingModelData'])
  while True:
    try:
      fd = open_port(find_port(), os.O_WRONLY | os.O_NONBLOCK)
    except OSError:
      time.sleep(1.0)
      continue
    messaging.drain_sock_raw(can)  # what came while there was no DashKit
    try:
      send(fd, can, sm)
    except OSError:  # the port went away
      pass
    os.close(fd)


def send(fd, can, sm):
  sent, party = {}, {}
  t_status = t_pause = 0.0
  pend = b''  # bytes of whole lines the port didn't take yet
  hold = False
  while True:
    out, now = [], time.monotonic()
    if now - t_pause >= 0.25:
      t_pause = now
      hold = paused()  # an install has the port: drain CAN, send nothing new
    for m in messaging.drain_sock(can, wait_for_one=True):
      for f in () if hold else m.can:
        src = f.src
        if src == 0:
          party[f.address] = f.dat
        if src not in (0, 2):
          continue
        addr = f.address
        if now - sent.get((src, addr), 0.0) < MIN_GAP:
          continue
        dat = f.dat
        if src == 2 and party.get(addr) == dat:  # the panda passed it through: already sent as bus 2
          continue
        sent[(src, addr)] = now
        out.append(b'C,%d,%x,%s\n' % (3 if src else 2, addr, dat.hex().encode()))
    if now - t_status >= 0.1:
      t_status = now
      sm.update(0)
      out.append(status_line(sm))
    if hold:  # finish only the line the DashKit has half of, so an install's first line starts clean
      out, pend = [], pend[:pend.find(b'\n') + 1]
    if not (out or pend):
      continue
    data = pend + b''.join(out)
    try:
      pend = data[os.write(fd, data):]
    except BlockingIOError:
      pend = data
    if len(pend) > 4096:  # the DashKit isn't reading: drop whole lines, but finish the one it has half of
      pend = pend[:pend.find(b'\n') + 1]


def spawn(job):
  # a job dies with this process (PR_SET_PDEATHSIG), so a restart never leaves two of it
  parent = os.getpid()
  pid = os.fork()
  if pid == 0:
    ctypes.CDLL(None).prctl(1, signal.SIGKILL)
    try:
      if os.getppid() == parent:  # not already orphaned
        job()
    except Exception:
      cloudlog.exception(f"dashkitd: {job.__name__}")
    finally:
      os._exit(1)
  return pid


def main():
  # Processes of their own: sharing the GIL with the sender, the reader fell behind a whole-bus stream and about half of
  # it was lost, and a cleanup of a full drive takes seconds. One that dies is started again.
  gc.freeze()  # shorter GC pauses in the reader, while the DashKit's 16 KB send buffer fills (~0.2 s), and shared memory
  jobs = {spawn(job): job for job in (reader, sender, cleaner)}
  while True:
    pid, status = os.wait()
    job = jobs.pop(pid)
    cloudlog.error(f"dashkitd: {job.__name__} ended ({status}), starting it again")
    time.sleep(RESTART_WAIT)
    jobs[spawn(job)] = job


if __name__ == '__main__':
  main()
