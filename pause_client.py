#!/usr/bin/env python3
"""Run on the training laptop, NOT in a terminal on the robot."""
import argparse
import os
import re
import select
import subprocess
import sys
import termios
import time
import tty


def exchange(proc, keyboard, output=print):
    buf, pending, last = b'', b'-', ''
    since = time.monotonic()
    while proc.poll() is None:
        ready,_,_ = select.select([proc.stdout,keyboard],[],[],1.)
        if not ready:
            continue
        if keyboard in ready:
            keys = os.read(keyboard,64).lower()
            if not keys or b'q' in keys:
                return
            if b's' in keys:
                pending, since = b's',time.monotonic()
            elif b'r' in keys and pending==b'-':
                pending, since = b'r',time.monotonic()
        if proc.stdout in ready:
            data = os.read(proc.stdout.fileno(),512)
            if not data:
                raise ConnectionError('SSH 通道关闭，需在车上核对锁停状态')
            buf += data
            while b'\n' in buf:
                line,buf = buf.split(b'\n',1)
                if not re.fullmatch(rb'[a-f0-9]{16} [A-Z_]+',line):
                    raise ValueError('无效暂停链路响应')
                if pending==b'r' and time.monotonic()-since>.20:
                    pending=b'-'
                proc.stdin.write(line[:16]+pending+b'\n')
                proc.stdin.flush()
                pending=b'-'
                status=line[17:].decode()
                if status!=last:
                    output(status,flush=True)
                    last=status
            if len(buf)>64:
                raise ValueError('无效响应长度')
    raise ConnectionError(f'SSH 已退出 {proc.returncode}')


def main():
    p=argparse.ArgumentParser(description='仅用于无动力演练。需预先配置可用 SSH 主机别名。')
    p.add_argument('host',help='user@host 或 SSH 主机别名')
    host=p.parse_args().host
    if not re.fullmatch('[a-zA-Z0-9_][a-zA-Z0-9_.@-]*',host):
        p.error('请用 SSH 主机别名')
    if not sys.stdin.isatty():
        p.error('请在电脑本地终端运行')
    print('s 暂停，r 仅在获准后请求恢复本次普通暂停，q 断开并锁停。不能用作急停。',flush=True)
    cmd=['ssh','-T','-o','BatchMode=yes',host,
         'cd "$HOME/up_ws" && exec socat STDIO UNIX-CONNECT:log/retry/console.sock']
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    old=termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin)
        exchange(proc,sys.stdin.fileno())
    finally:
        termios.tcsetattr(sys.stdin,termios.TCSADRAIN,old)
        proc.terminate()
        try:
            proc.wait(timeout=2.)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


if __name__=='__main__':
    main()
