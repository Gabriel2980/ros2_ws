import rclpy

from gpiozero import Motor
from rclpy.node import Node
from std_msgs.msg import Float64


class Motores(Node):
    def __init__(self):
        super().__init__('ControleMotores')

        #Variáveis
        self.dist_min = None
        self.t_dist = None
        self.velocidade_motores = 0
        self.sentido = 1
        self.declare_parameter('velocidade_desejada', 0.0)
        self.declare_parameter('aceleracao', 1.0)
        self.declare_parameter('desaceleracao', 1.5)
        self.declare_parameter('velocidade_aproximacao', 0.4)
        self.distanciaDesacelerar = 400
        self.distanciaParar = 200

        #forward/backward trocados: comando positivo = ida (s aumentando)
        self.motor = Motor(forward=27, backward=17, enable=18, pwm=True)

        #Subscriber

        self.create_timer(0.1, self.controleDeDistancia)
        
        self.pub_comando = self.create_publisher(Float64, '/motores/comando', 10)

        self.create_subscription(Float64, '/lidar/distance', self.distancia_minima_callback, 10)

        self.get_logger().info('Iniciando o controle de motores...')

    def distancia_minima_callback(self, msg):
        self.dist_min = msg.data * 1000 #m->mm
        self.t_dist = self.get_clock().now()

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
        desejada = self.get_parameter('velocidade_desejada').value

        if self.dist_min is None:
            return

        #LiDAR parou de publicar: para o motor
        if (self.get_clock().now() - self.t_dist).nanoseconds > 0.5e9:
            self.velocidade_motores = 0.0
            self.aplica_motor(self.velocidade_motores)
            self.pub_comando.publish(Float64(data=0.0))
            self.get_logger().warn('Sem dados do LiDAR: motor parado', throttle_duration_sec=2.0)
            return

        indo_para_obstaculo = desejada * self.sentido > 0

        if self.dist_min < self.distanciaParar and indo_para_obstaculo:
            self.velocidade_motores = 0.0
            self.aplica_motor(self.velocidade_motores)
            self.pub_comando.publish(Float64(data=float(self.velocidade_motores)))
            return
        elif self.dist_min < self.distanciaDesacelerar and indo_para_obstaculo:
            alvo = min(abs(desejada), self.get_parameter('velocidade_aproximacao').value) * self.sentido
        else:
            alvo = desejada

        #Acelera/desacelera aos poucos
        atual = self.velocidade_motores
        if atual * alvo < 0:
            alvo = 0.0
        lim = self.get_parameter('desaceleracao' if abs(alvo) < abs(atual) else 'aceleracao').value
        passo = lim * 0.1
        atual += max(-passo, min(passo, alvo - atual))
        self.velocidade_motores = max(-1.0, min(1.0, atual))

        #O sentido é o do movimento real do motor
        if self.velocidade_motores != 0.0:
            self.sentido = 1 if self.velocidade_motores > 0 else -1

        self.aplica_motor(self.velocidade_motores)
        self.pub_comando.publish(Float64(data=float(self.velocidade_motores)))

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