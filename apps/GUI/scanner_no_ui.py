from datetime import datetime
import socket
import json
import numpy as np

from apps.config.config_loader import config


def get_sdatetime():
    """Return datetime in YYYYMMDDHHMMSSmmm format."""
    now = datetime.now()
    return now.strftime("%Y%m%d%H%M%S") + f"{int(now.microsecond / 1000):03d}"


def has_consecutive_true_np(mask, n=5):
    """Check whether at least n consecutive points are True."""
    mask = np.asarray(mask, dtype=bool)

    if len(mask) < n:
        return False

    return np.any(
        np.convolve(
            mask.astype(int),
            np.ones(n, dtype=int),
            mode="valid"
        ) >= n
    )


class LiDARScannerUI:
    def __init__(self, num_points, max_distance_mm, zones):
        self.num_points = num_points
        self.max_distance_mm = max_distance_mm
        self.zones = zones

        # Zone state
        self.zone_states = ["leave"] * len(self.zones)
        self.presence_count = [0] * len(self.zones)
        self.miss_count = [0] * len(self.zones)

    def update_plot(self, distance, server_sock: socket.socket, crc16_lookup):
        """
        Process LiDAR distances, update zone states,
        and send a packet whenever a zone state changes.

        The method name is retained for compatibility.
        No UI or plotting is performed.
        """
        distance = np.asarray(distance)

        if distance.ndim != 1 or len(distance) != self.num_points:
            raise ValueError(
                f"Expected {self.num_points} distance points, "
                f"got shape {distance.shape}"
            )

        for idx, (min_r, max_r, min_a_deg, max_a_deg) in enumerate(
            self.zones
        ):
            # Zone angle mask
            min_a = np.radians(min_a_deg)
            max_a = np.radians(max_a_deg)

            # Preserve the original 0–180 degree sweep mapping.
            theta = np.linspace(0, np.pi, self.num_points)

            theta_mask = (theta >= min_a) & (theta <= max_a)

            # Zone distance mask
            r_mask = (distance >= min_r) & (distance <= max_r)

            mask = theta_mask & r_mask

            prev_state = self.zone_states[idx]

            # Debounce counters
            if has_consecutive_true_np(mask, n=5):
                self.presence_count[idx] += 1
                self.miss_count[idx] = 0
            else:
                self.miss_count[idx] += 1
                self.presence_count[idx] = 0

            # Update state
            frame_on = int(config.config["debounce"]["frame_on"])
            frame_off = int(config.config["debounce"]["frame_off"])

            if self.presence_count[idx] >= frame_on:
                self.zone_states[idx] = "presence"
            elif self.miss_count[idx] >= frame_off:
                self.zone_states[idx] = "leave"

            # Send packet only when state changes
            if self.zone_states[idx] != prev_state:
                print(f"Zone {idx + 1} -> {self.zone_states[idx]}")

                if self.zone_states[idx] == "presence":
                    vd_detect = 1
                    vd_direction = 1
                    lidar1_detect = 1
                else:
                    vd_detect = 2
                    vd_direction = 1
                    lidar1_detect = 0

                message_dict = {
                    "header": {
                        "sender": 116,
                        "receiver": 100,
                        "datetime": get_sdatetime(),
                        "msg": 7,
                        "seq": 10
                    },
                    "data": {
                        "status": 1,
                        "direction": [
                            vd_detect,
                            vd_direction,
                            0,
                            f"00000000000{lidar1_detect}0000",
                            "0000000000000000"
                        ]
                    }
                }

                # Dict -> JSON -> bytes
                message_bytes = json.dumps(
                    message_dict,
                    separators=(",", ":")
                ).encode("utf-8")

                # CRC
                crc_val = crc16_lookup(message_bytes)
                crc_str = f"{crc_val:04X}".encode("utf-8")

                # Build packet
                packet = b"\x02" + message_bytes + crc_str + b"\x03"

                print("[SERVER] Sending packet:", packet)

                try:
                    server_sock.sendall(packet)
                    print("Packet sent to client.")
                except OSError as exc:
                    print(f"[SERVER] Failed to send packet: {exc}")
