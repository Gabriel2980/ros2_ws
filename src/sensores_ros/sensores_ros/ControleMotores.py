import rclpy
import re

from gpiozero import Motor
from rclpy.node import Node
from std_msgs.msg import String, Float64


class Motores(Node):
    def __init__(self):
        super().__init__('ControleMotores')

        #Variáveis
        self.parada = None
        self.t_parada = None
        self.velocidade_motores = 0.0
        self.sentido = None
        self.declare_parameter('velocidade_desejada', 0.0)

        self.motor1 = Motor(forward=17, backward=27, enable=18, pwm=True)
        self.motor2 = Motor(forward=23, backward=24, enable=22, pwm=True)

        #Subscriber

        self.create_timer(0.1, self.controleDeDistancia)
        
        self.create_subscription(String, '/pose/resumo', self.pose_resumo_callback, 10)

        self.create_subscription(String, '/lidar/parada', self.parada_callback, 10)

        self.pub_comando = self.create_publisher(Float64, '/motores/comando', 10)

        self.get_logger().info('Iniciando o controle de motores...')

    def pose_resumo_callback(self, msg: String):
        msg = re.search(r'sentido=(ida|volta)', msg.data)
        if msg is None:
            return
        self.sentido = 1 if msg.group(1) == 'ida' else -1
        self.get_logger().info(f'sentido = {self.sentido}', throttle_duration_sec=2.0)

    def parada_callback(self, msg):
        self.parada = msg.data
        self.t_parada = self.get_clock().now()  

    def aplica_motor(self, v):
        #Aceita de 1 a -1
        v = max(-1.0, min(1.0, float(v)))
        if v > 0:
            self.motor1.forward(v)
            self.motor2.forward(v)
        elif v < 0:
            self.motor1.backward(-v)
            self.motor2.backward(-v)
        else:
            self.motor1.stop()
            self.motor2.stop()

    def controleDeDistancia(self):
        desejada = float(self.get_parameter('velocidade_desejada').value)
        desejada = max(-1.0, min(1.0, desejada))
        
        parar = self.parada == 'Requisito de seguranca: parada do movimento'
        desacelerar = self.parada == 'Requisito de seguranca: desacelerar'
        indo_para_obstaculo = self.sentido is None or (desejada * self.sentido > 0 or self.velocidade_motores * self.sentido > 0)

        sem_dados = (self.t_parada is None or (self.get_clock().now() - self.t_parada).nanoseconds > 0.5e9)

        aceleracao = max(-0.1, min(0.1, desejada - self.velocidade_motores))

        if sem_dados or (parar and indo_para_obstaculo):
            self.velocidade_motores = 0.0
        elif desacelerar and indo_para_obstaculo:
            alvo = max(-0.1, min(0.1, desejada))
            self.velocidade_motores += max(-0.1, min(0.1, alvo - self.velocidade_motores))
        else:
            self.velocidade_motores += aceleracao

        self.aplica_motor(self.velocidade_motores)
        self.pub_comando.publish(Float64(data=self.velocidade_motores))

    def destroy_node(self):
        self.motor1.stop()
        self.motor2.stop()
        self.motor1.close()
        self.motor2.close()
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
