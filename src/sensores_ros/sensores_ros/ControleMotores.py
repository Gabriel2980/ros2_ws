import rclpy
import re

from gpiozero import Motor
from rclpy.node import Node
from std_msgs.msg import String


class Motores(Node):
    def __init__(self):
        super().__init__('ControleMotores')

        #Variáveis
        self.parada = None
        self.velocidade_motores = 0.0
        self.sentido = None
        self.declare_parameter('velocidade_desejada', 0.0)

        self.motor = Motor(forward=17, backward=27, enable=18, pwm=True)

        #Subscriber

        self.create_timer(0.1, self.controleDeDistancia)
        
        self.create_subscription(String, '/pose/resumo', self.pose_resumo_callback, 10)

        self.create_subscription(String, '/lidar/parada', self.parada_callback, 10)

        self.get_logger().info('Iniciando o controle de motores...')

    def pose_resumo_callback(self, msg: String):
        msg = re.search(r'sentido=(ida|volta)', msg.data)
        if msg is None:
            return
        self.sentido = 1 if msg.group(1) == 'ida' else -1
        self.get_logger().info(f'sentido = {self.sentido}')

    def parada_callback(self, msg):
        self.parada = msg.data   

    def aplica_motor(self, v):
        #Aceita de 1 a -1
        v = max(-1.0, min(1.0, float(v)))
        if v > 0:
            self.motor.forward(v)
        elif v < 0:
            self.motor.backward(-v)
        else:
            self.motor.stop()

    def controleDeDistancia(self):
        desejada = float(self.get_parameter('velocidade_desejada').value)
        desejada = max(-1.0, min(1.0, desejada))
        
        parar = self.parada == 'Requisito de seguranca: parada do movimento'
        if (self.sentido > 0 and desejada > 0) or (self.sentido < 0 and desejada < 0):
            indo_para_obstaculo = True
        else:
            indo_para_obstaculo = False

        if parar and indo_para_obstaculo:
            self.velocidade_motores = 0
        else:
            self.velocidade_motores = desejada

        self.aplica_motor(self.velocidade_motores)

    def destroy_node(self):
        self.motor.stop()
        self.motor.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Motores()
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
