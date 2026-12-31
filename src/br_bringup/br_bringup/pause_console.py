"""Training only. Timeliness is measured round trip to the operator's PC."""
from collections import deque
from pathlib import Path
import secrets
import socket
import stat


class PauseConsole:
    PERIOD = .05
    TTL = .30

    def __init__(self, folder):
        # Caller holds the exclusive rehearsal lease for this workspace.
        self.path = Path(folder)/'console.sock'
        if self.path.exists():
            if not stat.S_ISSOCK(self.path.lstat().st_mode):
                raise FileExistsError(self.path)
            self.path.unlink()
        self.listener = socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        self.listener.bind(str(self.path))
        self.path.chmod(0o600)
        self.listener.setblocking(False)
        self.listener.listen(1)
        self.conn = None
        self.alive = False
        self.challenges = deque()
        self.reason = 'not_connected'
        self.max_poll_gap = 0.
        self.previous = None

    def drop(self, reason='closed'):
        self.reason = reason
        if self.conn:
            self.conn.close()
        self.conn = None
        self.challenges.clear()
        self.alive = False

    def poll(self, now, state):
        """Only a fresh reply to a server challenge may carry s or r."""
        if self.previous is not None:
            self.max_poll_gap = max(self.max_poll_gap, now-self.previous)
        self.previous = now
        if self.conn is None:
            try:
                self.conn,_ = self.listener.accept()
            except BlockingIOError:
                return ''
            self.conn.setblocking(False)
            self.max_poll_gap = 0.
            self.data = b''
            self.expiry = now+self.TTL
            self.next_send = now
        if now>=self.expiry:
            self.drop('heartbeat_timeout')
            return ''
        key = ''
        try:
            if now>=self.next_send:
                token=secrets.token_hex(8).encode()
                self.challenges.append((token,now))
                self.conn.sendall(token+b' '+state.encode()+b'\n')
                self.next_send = now+self.PERIOD
            try:
                data=self.conn.recv(512)
            except BlockingIOError:
                return ''
            if not data:
                self.drop('peer_closed')
                return ''
            self.data += data
            while b'\n' in self.data:
                line,self.data = self.data.split(b'\n',1)
                if len(line)!=17 or line[-1:] not in (b'-',b's',b'r'):
                    self.drop('invalid_frame')
                    return ''
                while self.challenges:
                    token,sent = self.challenges.popleft()
                    if token==line[:-1] and now-sent<self.TTL:
                        break
                else:
                    self.drop('stale_reply')
                    return ''
                self.alive=True
                self.reason='connected'
                # A delayed response cannot extend the TTL past send + TTL.
                self.expiry=sent+self.TTL
                if line[-1:]==b's' or (not key and line[-1:]==b'r'):
                    key=chr(line[-1])
            if len(self.data)>17:
                self.drop()
                return ''
        except OSError:
            self.drop()
            return ''
        return key

    def close(self):
        self.drop()
        self.listener.close()
        self.path.unlink(missing_ok=True)
