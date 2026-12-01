import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from ament_index_python.packages import get_package_share_directory

PNG = os.path.join(get_package_share_directory('sensores_ros'), 'mapas', 'patio.png')
#Calibração
RES = 0.05 * (10 / 2.987868762)
ORIGEM_X, ORIGEM_Y = -20.0, -9.0   # canto inferior esquerdo da imagem no map


class FundoPatio(Node):

    def __init__(self):
        super().__init__('fundo_patio')

        qos = QoSProfile(depth=1)
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.pub = self.create_publisher(OccupancyGrid, '/mapa_fundo', qos)

        img = cv2.imread(PNG, cv2.IMREAD_GRAYSCALE)
        if img is None:
            self.get_logger().error(f'Não consegui abrir a imagem: {PNG}')
            raise FileNotFoundError(PNG)

        img = cv2.flip(img, 0)   #y do mapa cresce para cima, y da imagem para baixo
        h, w = img.shape


        dados = ((255 - img.astype(np.float32)) / 255.0 * 60.0).astype(np.int8)

        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.resolution = RES
        msg.info.width = w
        msg.info.height = h
        msg.info.origin.position.x = ORIGEM_X
        msg.info.origin.position.y = ORIGEM_Y
        msg.info.origin.position.z = -0.05
        msg.info.origin.orientation.w = 1.0
        msg.data = dados.flatten().tolist()

        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)
        self.get_logger().info(f'Fundo publicado em /mapa_fundo ({w}x{h}px)')


def main(args=None):
    rclpy.init(args=args)
    node = FundoPatio()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()