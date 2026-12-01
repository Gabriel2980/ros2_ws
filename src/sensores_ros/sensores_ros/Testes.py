import rclpy
import serial
import re
import math

from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSDurabilityPolicy
)


class SensorUWB(Node):

    def __init__(self):
        super().__init__('UWBDistancia')

        # Conexão serial UWB
        porta = '/dev/ttyUSB1'
        baudrate = 115200
        self.sensor = serial.Serial(porta, baudrate, timeout=1)

        # Variáveis
        self.distancias = []
        self.tamanho_media = 100
        self.posicaoInicial = None

        # Configuração do timer
        self.timer = self.create_timer(0.1, self.ler_serial)

        # Publishers
        self.publisher = self.create_publisher(
            Marker, '/uwb/circle', 10
        )

        self.publisher_distancia = self.create_publisher(
            Float64, '/uwb/distance', 10
        )

        # QoS da âncora
        qos_ancora = QoSProfile(depth=1)
        qos_ancora.reliability = QoSReliabilityPolicy.RELIABLE
        qos_ancora.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL

        # Subscriber da posição da âncora
        self.create_subscription(
            Point,
            '/uwb/ancora',
            self.subscriber_posicao_callback,
            qos_ancora
        )

        self.get_logger().info('Lendo dados do UWB...')
        self.get_logger().info('Aguardando 100 medições para calcular a média...')

    # Leitura serial
    
    def ler_serial(self):

        linha = self.sensor.readline().decode(
            'utf-8', errors='ignore'
        ).strip()

        if linha:
            resultado = re.search(
                r'Range:\s*(\d+(?:\.\d+)?)', linha
            )

            if resultado:
                distancia = float(resultado.group(1))

                self.distancias.append(distancia)

                self.get_logger().info(
                    f'Leitura {len(self.distancias)}/100: {distancia:.3f}'
                )

                if len(self.distancias) == 100:

                    # Calcula a média
                    media = sum(self.distancias) / 100

                    # Correção de escala
                    media_corrigida = media / 1

                    self.get_logger().info(
                        f'MÉDIA FINAL: {media_corrigida:.3f} m'
                    )

                    # Publica a distância uma única vez
                    msg = Float64()
                    msg.data = media_corrigida
                    self.publisher_distancia.publish(msg)

                    # Publica a circunferência uma única vez
                    self.publicarPosicao(media_corrigida)

                    # Para o timer
                    self.timer.cancel()

                    # Fecha a comunicação serial
                    self.sensor.close()

                    self.get_logger().info(
                        '100 medições concluídas. Leitura encerrada!'
                    )

    # Publicação da circunferência
    def publicarPosicao(self, distancia):

        if self.posicaoInicial is None:
            self.get_logger().warn(
                'Aguardando posição da âncora!'
            )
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

        # Gera a circunferência
        for i in range(101):

            angulo = 2 * math.pi * i / 100

            ponto = Point()

            ponto.x = (
                self.posicaoInicial[0]
                + distancia * math.cos(angulo)
            )

            ponto.y = (
                self.posicaoInicial[1]
                + distancia * math.sin(angulo)
            )

            ponto.z = self.posicaoInicial[2]

            marcador.points.append(ponto)

        self.publisher.publish(marcador)

    # Recebe posição da âncora
    def subscriber_posicao_callback(self, msg):

        self.posicaoInicial = (
            msg.x,
            msg.y,
            msg.z
        )

        self.get_logger().info(
            f'Posição da âncora recebida: {self.posicaoInicial}'
        )

    # Encerramento
    def destroy_node(self):

        if self.sensor.is_open:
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