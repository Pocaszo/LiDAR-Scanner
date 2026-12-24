import threading
import time
import socket

from apps.config.config_loader import config
from apps.interface.tcp_socket_noui import TCPSocketInterface
from apps.utils.vd_crc import crc16_lookup
from apps.GUI.scanner_no_ui import LiDARScannerUI


# ===================== Configuration =====================

LISTENER_IP = config.config["client"]["ip"]
LISTENER_PORT = config.config["client"]["port"]

SERVER_IP = config.config["server"]["ip"]
SERVER_PORT = config.config["server"]["port"]

NUM_POINTS = int(config.config["radar"]["num_points"])
UPDATE_MS = int(config.config["radar"]["update_ms"])
MAX_DISTANCE_MM = config.config["radar"]["max_distance_mm"]

ZONES = [
    (
        z["min_radius_mm"],
        z["max_radius_mm"],
        z["min_angle_deg"],
        z["max_angle_deg"],
    )
    for z in config.config["zones"]
]


# ===================== Initialization =====================

lidar_scanner = LiDARScannerUI(
    NUM_POINTS,
    MAX_DISTANCE_MM,
    ZONES
)

tcp_interface = TCPSocketInterface(crc16_lookup)

tcp_interface.lidar_connect(LISTENER_IP, LISTENER_PORT)
tcp_interface.start_lane_server(SERVER_IP, SERVER_PORT)


# ===================== TCP Listener Thread =====================

listener_thread = threading.Thread(
    target=tcp_interface.lane_listener,
    args=(tcp_interface.server_sock,),
    daemon=True
)

listener_thread.start()


# ===================== LiDAR Receiver =====================

def chunk_receiver():
    """
    Receive LiDAR data, decode payload, and process zone detection.
    No GUI or Tkinter event loop is required.
    """
    buffer = b""
    lidar_sock = tcp_interface.lidar_client_sock

    while True:
        try:
            chunk = lidar_sock.recv(4096)

            if not chunk:
                print("[LiDAR] Connection closed.")
                break

            buffer += chunk

            # Process every complete payload currently in the buffer.
            while True:
                payload, buffer = tcp_interface.process_buffer(buffer)

                if payload is None:
                    break

                distance = tcp_interface.decode_payload(payload)

                lidar_scanner.update_plot(
                    distance,
                    tcp_interface.server_sock,
                    crc16_lookup
                )

        except BlockingIOError:
            time.sleep(UPDATE_MS / 1000.0)

        except (ConnectionError, OSError) as exc:
            print(f"[LiDAR] Socket error: {exc}")
            break

        except Exception as exc:
            print(f"[LiDAR] Processing error: {exc}")
            time.sleep(UPDATE_MS / 1000.0)


# ===================== Main Loop =====================

if __name__ == "__main__":
    try:
        print("[SYSTEM] LiDAR Vehicle Detector started.")
        chunk_receiver()

    except KeyboardInterrupt:
        print("\n[SYSTEM] Shutting down...")

    finally:
        for sock_name in ("lidar_client_sock", "server_sock"):
            sock = getattr(tcp_interface, sock_name, None)

            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

        print("[SYSTEM] Shutdown complete.")
