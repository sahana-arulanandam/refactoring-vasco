import rclpy
from rclpy.node import Node

from sensor_msgs.msg import NavSatFix
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA

from pyproj import Proj, Transformer

class GnssToMarkerPyproj(Node):

    def __init__(self):
        super().__init__('gnss_to_marker_pyproj')

        self.subscription = self.create_subscription(
            NavSatFix,
            'gnss',
            self.gnss_callback,
            10)

        self.publisher = self.create_publisher(
            Marker,
            'gnss_marker',
            10)

        self.ref_utm_x = None
        self.ref_utm_y = None

        # We will initialize transformer on first message, after knowing the lat/lon zone
        self.transformer = None

    def gnss_callback(self, msg: NavSatFix):
        if msg.status.status < 0:
            self.get_logger().warn('Ignoring invalid GNSS fix')
            return

        lat = msg.latitude
        lon = msg.longitude

        if self.transformer is None:
            # Initialize transformer from WGS84 to UTM zone corresponding to first fix
            utm_zone = int((lon + 180) / 6) + 1
            is_northern = lat >= 0

            proj_utm_str = f"+proj=utm +zone={utm_zone} +{'north' if is_northern else 'south'} +ellps=WGS84 +datum=WGS84 +units=m +no_defs"

            self.get_logger().info(f'Using UTM zone {utm_zone} {"N" if is_northern else "S"} for projection')

            self.transformer = Transformer.from_crs("epsg:4326", proj_utm_str, always_xy=True)

            # Set the first UTM position as reference origin
            self.ref_utm_x, self.ref_utm_y = self.transformer.transform(lon, lat)
            self.get_logger().info(f'Set reference UTM origin at x={self.ref_utm_x:.2f}, y={self.ref_utm_y:.2f}')
            return  # Don't publish marker on first message (origin)

        # Convert current lat/lon to UTM
        utm_x, utm_y = self.transformer.transform(lon, lat)

        # Compute local coordinates relative to reference
        local_x = utm_x - self.ref_utm_x
        local_y = utm_y - self.ref_utm_y

        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'gnss_marker'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = local_x
        marker.pose.position.y = local_y
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0
        marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
        marker.lifetime.sec = 1
        marker.lifetime.nanosec = 0

        self.publisher.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = GnssToMarkerPyproj()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

