from __future__ import annotations

from typing import Sequence

from .mock_rover_sim import MockRoverSim
from .protocol_codec import ROVER2WD_UDP_CMD_PORT, ROVER2WD_UDP_TELEM_PORT

try:
    import rclpy
    from rclpy.node import Node

    RCLPY_AVAILABLE = True
except ImportError:
    rclpy = None
    Node = object
    RCLPY_AVAILABLE = False


class SimRoverNode(Node):
    def __init__(self) -> None:
        if not RCLPY_AVAILABLE:
            raise RuntimeError("rclpy is not available in this Python environment")
        super().__init__("sim_rover_node")

        self.declare_parameter("cmd_host", "0.0.0.0")
        self.declare_parameter("cmd_port", ROVER2WD_UDP_CMD_PORT)
        self.declare_parameter("telem_host", "127.0.0.1")
        self.declare_parameter("telem_port", ROVER2WD_UDP_TELEM_PORT)
        self.declare_parameter("physics_rate_hz", 60.0)
        self.declare_parameter("telem_rate_hz", 25.0)

        self._sim = MockRoverSim(
            cmd_host=str(self.get_parameter("cmd_host").value),
            cmd_port=int(self.get_parameter("cmd_port").value),
            telem_host=str(self.get_parameter("telem_host").value),
            telem_port=int(self.get_parameter("telem_port").value),
            physics_rate_hz=float(self.get_parameter("physics_rate_hz").value),
            telem_rate_hz=float(self.get_parameter("telem_rate_hz").value),
            bind_sockets=True,
        )
        self._sim.start()

    def destroy_node(self) -> None:
        self._sim.stop()
        super().destroy_node()


def main(args: Sequence[str] | None = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("rclpy is required to launch sim_rover_node")
    rclpy.init(args=args)
    node = SimRoverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
