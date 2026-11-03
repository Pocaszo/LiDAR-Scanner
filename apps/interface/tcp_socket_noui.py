import socket
import json
import numpy as np

from datetime import datetime
from apps.config.config_loader import config


def get_sdatetime():
    """Return datetime in YYYYMMDDHHMMSSmmm format."""
    now = datetime.now()
    return now.strftime("%Y%m%d%H%M%S") + f"{int(now.microsecond / 1000):03d}"


class TCPSocketInterface:
    def __init__(self, crc16_lookup):
        self.lidar_client_sock = None
        self.server_sock = None
        self.lane_server_sock = None
        self.crc16_lookup = crc16_lookup

        # TCP receive buffer for the lane client
        self._recv_buffer = bytearray()

    # ===================== LiDAR Connection =====================

    def lidar_connect(self, server_ip: str, server_port: int):
        self.lidar_client_sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM
        )

        self.lidar_client_sock.connect((server_ip, server_port))
        self.lidar_client_sock.setblocking(False)

        start_message = bytes.fromhex(
            config.config["client"]["start_message_hex"]
        )
        self.lidar_client_sock.sendall(start_message)

        print(
            f"[LiDAR] Connected to {server_ip}:{server_port}; "
            "start message sent."
        )

    # ===================== Lane TCP Server =====================

    def start_lane_server(self, server_ip: str, server_port: int):
        self.lane_server_sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM
        )

        self.lane_server_sock.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1
        )

        self.lane_server_sock.bind((server_ip, server_port))
        self.lane_server_sock.listen(1)

        print(f"[SERVER] Listening on {server_ip}:{server_port} ...")

        self.server_sock, addr = self.lane_server_sock.accept()
        print(f"[SERVER] Client connected: {addr}")

    # ===================== Receive Thread =====================

    def lane_listener(self, sock: socket.socket):
        """
        Receive TCP stream data and process complete STX/ETX packets.
        Does not depend on Tkinter or any GUI event loop.
        """
        try:
            while True:
                data = sock.recv(4096)

                if not data:
                    print("[SERVER] Client disconnected.")
                    break

                self._recv_buffer.extend(data)

                # TCP recv boundaries are not packet boundaries.
                while True:
                    packet = self._extract_packet()

                    if packet is None:
                        break

                    self.handle_message(packet)

        except (ConnectionError, OSError) as exc:
            print(f"[SERVER] Receive error: {exc}")

        finally:
            print("[SERVER] Listener stopped.")

    def _extract_packet(self):
        """
        Extract one complete packet:
            STX + JSON + 4 ASCII CRC hex characters + ETX

        Retain incomplete data for the next recv().
        """
        start_idx = self._recv_buffer.find(b"\x02")

        if start_idx == -1:
            self._recv_buffer.clear()
            return None

        if start_idx > 0:
            del self._recv_buffer[:start_idx]

        end_idx = self._recv_buffer.find(b"\x03", 1)

        if end_idx == -1:
            return None

        packet = bytes(self._recv_buffer[:end_idx + 1])
        del self._recv_buffer[:end_idx + 1]

        return packet

    # ===================== Message Handler =====================

    def handle_message(self, data: bytes):
        try:
            print("[SERVER] Received raw:", data)

            if not (
                data.startswith(b"\x02")
                and data.endswith(b"\x03")
            ):
                print("[SERVER] Invalid packet boundary.")
                return

            # Remove STX and ETX
            core = data[1:-1]

            # JSON + 4 ASCII hexadecimal CRC characters
            if len(core) <= 4:
                print("[SERVER] Packet too short.")
                return

            json_part = core[:-4]
            crc_part = core[-4:]

            try:
                recv_crc = int(crc_part.decode("ascii"), 16)
                message = json.loads(json_part.decode("utf-8"))
            except (ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                print(f"[SERVER] Invalid JSON/CRC format: {exc}")
                return

            calc_crc = self.crc16_lookup(json_part)

            print(f"[SERVER] Message: {json.dumps(message, indent=2)}")
            print(
                f"[SERVER] CRC calc={calc_crc:04X}, "
                f"CRC recv={recv_crc:04X}"
            )

            if recv_crc != calc_crc:
                print("[SERVER] CRC FAIL")
                return

            print(f"[SERVER] CRC OK ({recv_crc:04X})")

            # Send status response
            message_status = {
                "header": {
                    "sender": 116,
                    "receiver": 100,
                    "datetime": get_sdatetime(),
                    "msg": 5,
                    "seq": 10
                },
                "data": {
                    "status": 1
                }
            }

            message_bytes = json.dumps(
                message_status,
                separators=(",", ":")
            ).encode("utf-8")

            crc_val = self.crc16_lookup(message_bytes)
            crc_str = f"{crc_val:04X}".encode("ascii")

            packet = b"\x02" + message_bytes + crc_str + b"\x03"

            if self.server_sock is not None:
                self.server_sock.sendall(packet)
                print("[SERVER] Status response sent.")

            # Restart/request the next LiDAR measurement
            if self.lidar_client_sock is not None:
                start_message = bytes.fromhex(
                    config.config["client"]["start_message_hex"]
                )
                self.lidar_client_sock.sendall(start_message)
                print("[SERVER] LiDAR start message sent.")

        except (ConnectionError, OSError) as exc:
            print(f"[SERVER] Socket operation failed: {exc}")

        except Exception as exc:
            print(f"[SERVER] Message handling error: {exc}")

    # ===================== LiDAR Payload Processing =====================

    def process_buffer(self, buffer: bytes):
        """
        Extract the LiDAR payload from the existing device frame format.
        """
        start_idx = buffer.rfind(b"\x02\x02\x02\x02")

        if start_idx == -1:
            return None, buffer

        payload_start = start_idx + 85
        payload_end = payload_start + 720

        if len(buffer) < payload_end:
            return None, buffer

        payload = buffer[payload_start:payload_end]
        buffer = buffer[payload_end:]

        return payload, buffer

    def decode_payload(self, payload: bytes):
        """Decode big-endian uint16 distance measurements."""
        num_points = int(config.config["radar"]["num_points"])
        max_distance = int(config.config["radar"]["max_distance_mm"])

        distance = np.frombuffer(payload, dtype=">u2")

        if len(distance) < num_points:
            distance = np.pad(
                distance,
                (0, num_points - len(distance)),
                mode="constant"
            )
        else:
            distance = distance[:num_points]

        distance = np.clip(distance, 0, max_distance)

        return distance

    # ===================== Cleanup =====================

    def close(self):
        """Close sockets safely."""
        sockets = (
            "server_sock",
            "lane_server_sock",
            "lidar_client_sock"
        )

        for name in sockets:
            sock = getattr(self, name, None)

            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

                try:
                    sock.close()
                except OSError:
                    pass

                setattr(self, name, None)

        print("[SYSTEM] TCP sockets closed.")
