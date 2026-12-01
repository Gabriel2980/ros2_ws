import rclpy
import serial
import re
import math

from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy


class SensorUWB(Node):
    def __init__(self):
        super().__init__('UWBDistancia')

        #Coneção serial UWB
        porta = '/dev/ttyUSB1'
        baudrate = 115200
        self.sensor = serial.Serial(porta, baudrate, timeout=1)

        #Variáveis
        self.ultimas_distancias = []
        self.tamanho_media = 5
        self.posicaoInicial = None

        #Publisher / Subscriber

        self.timer = self.create_timer(0.1, self.ler_serial)

        self.publisher = self.create_publisher(Marker,'/uwb/circle',10)
        self.publisher_distancia = self.create_publisher(Float64, '/uwb/distance', 10)

        qos_ancora = QoSProfile(depth=1)
        qos_ancora.reliability = QoSReliabilityPolicy.RELIABLE
        qos_ancora.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(Point, '/ekf/ancora', self.subscriber_posicao_callback, qos_ancora)

        self.get_logger().info('Lendo dados do UWB...')

    def ler_serial(self):
        linha = self.sensor.readline().decode('utf-8', errors='ignore').strip()

        if linha:
            resultado = re.search(r'Range:\s*(\d+(?:\.\d+)?)', linha)

            if resultado:
                distancia_bruta = float(resultado.group(1))
                # Calibração UWB
                if distancia_bruta < 0.05:
                    distancia_bruta = 0.05
                    self.get_logger().warn('Distância muito peguena entre os sensores')
                    return
                
                distancia = distancia_bruta - 1
                self.get_logger().info(f'Distância UWB: {distancia:.3f} m')

                self.ultimas_distancias.append(distancia)

                if len(self.ultimas_distancias) > self.tamanho_media:
                    self.ultimas_distancias.pop(0)

                media_distancias = sum(self.ultimas_distancias) / len(self.ultimas_distancias)

                self.publicarPosicao(media_distancias)

    def publicarPosicao(self, distancia):
        if self.posicaoInicial is None:
            #self.get_logger().warn('Aguardando posição da âncora...')
            return
        marcador = Marker()

        marcador.header.frame_id = 'map'
        marcador.header.stamp = self.get_clock().now().to_msg()

        marcador.ns = 'uwb'
        marcador.id = 0
        marcador.type = Marker.LINE_STRIP
        marcador.action = Marker.ADD
        
        marcador.scale.x = 0.03
        marcador.color.r = 0.0
        marcador.color.g = 1.0
        marcador.color.b = 0.0
        marcador.color.a = 1.0

        for i in range(101):
            angulo = 2*math.pi * i / 100

            ponto = Point()

            ponto.x = self.posicaoInicial[0] + distancia * math.cos(angulo)
            ponto.y = self.posicaoInicial[1] + distancia * math.sin(angulo)
            ponto.z = self.posicaoInicial[2]

            marcador.points.append(ponto)

        self.publisher.publish(marcador)

        msg = Float64()
        msg.data = distancia
        self.publisher_distancia.publish(msg)

    def subscriber_posicao_callback(self, msg):            
        self.posicaoInicial = (msg.x, msg.y, msg.z)


    def destroy_node(self):
        self.sensor.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = SensorUWB()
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
