"""gateway.server 에 명령 한 줄을 보내고 응답을 출력한다.

python -m gateway.client forward 50
python -m gateway.client turn -90
python -m gateway.client status
"""

import socket
import sys


def send(line: str, host="127.0.0.1", port=8765, timeout=120.0) -> str:
    with socket.create_connection((host, port), timeout=timeout) as s:
        s.sendall((line.strip() + "\n").encode("utf-8"))
        buf = b""
        while not buf.endswith(b"\n"):
            chunk = s.recv(4096)
            if not chunk:
                break
            buf += chunk
    return buf.decode("utf-8").strip()


if __name__ == "__main__":
    print(send(" ".join(sys.argv[1:])))
