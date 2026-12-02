import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, Float64MultiArray, String

class SensorLiDAR(Node):
    def __init__(self):
        super().__init__('LiDARDistancia')
        
        #Limite de distância para o LiDAR
        self.parado = False
        self.Limite_Parar = 200
        self.Limite_Continuar = self.Limite_Parar + 20
        self.contador = 0
        self.angulo_centro = np.pi
        self.utilizarThetaEKF = True
        self.declare_parameter('angulo_abertura_deg', 2)
        self.ultima_dist = float('inf')

        #Publisher / Subscriber

        self.create_subscription(LaserScan, '/scan', self.callback_sensor, qos_profile_sensor_data)

        self.create_subscription(Float64, '/ekf/theta', self.callback_theta, 10)

        self.pub_dist = self.create_publisher(Float64, '/lidar/distance', 10)

        self.pub_lasers_validos = self.create_publisher(Float64MultiArray, '/lidar/lasers', 10)

        self.pedido_parada = self.create_publisher(String, '/lidar/parada', 10)

        self.get_logger().info('Aguardando dados em /scan...')
        

    def callback_sensor(self, msg):
            #Ignora a primeira varredura
            if self.contador == 0:
                self.contador += 1
                return
            
            distancias = np.array(msg.ranges, dtype=float)
            angulos = msg.angle_min + np.arange(len(distancias)) * msg.angle_increment

            centro = self.angulo_centro
            meia = np.radians(self.get_parameter('angulo_abertura_deg').value)

            #diferença angular normalizada em [-pi, pi], para funcionar mesmo cruzando 0°/360°
            diff = (angulos - centro + np.pi) % (2 * np.pi) - np.pi
            no_setor = np.abs(diff) <= meia

            validos = np.isfinite(distancias) & (distancias >= msg.range_min) & (distancias <= msg.range_max)


            dist_v = distancias[validos] * 1000
            setor_v = no_setor[validos]
            rel_v = diff[validos]
                        
            self.contador += 1

            lasers = Float64MultiArray()
            lasers.data = np.column_stack((rel_v[setor_v], dist_v[setor_v] / 1000.0)).flatten().tolist()
            self.pub_lasers_validos.publish(lasers)

            if setor_v.any():
                dist_min = float(dist_v[setor_v].min())
                self.ultima_dist = dist_min
            elif self.ultima_dist <= 500:
                dist_min = 0.0
            else:
                dist_min = float('inf')
      
            msg_d = Float64()
            msg_d.data = dist_min / 1000.0   # mm -> m
            self.pub_dist.publish(msg_d)

            msg_parada = String()
            #Imprime um aviso caso a distância mínima medida seja menor que o Limite_Parar em milímetros
            if dist_min <= self.Limite_Parar and self.parado == False:
                self.parado = True
                #self.get_logger().warning(f'Varredura {self.contador}: 'f'distancia minima = {dist_min:.0f} mm')
                #self.get_logger().warning('Requisito de seguranca: parada do movimento')
                msg_parada.data = 'Requisito de seguranca: parada do movimento'
                self.pedido_parada.publish(msg_parada)
            elif dist_min > self.Limite_Continuar and self.parado == True:
                self.parado = False
                #self.get_logger().info(f'Varredura {self.contador}: 'f'distancia minima = {dist_min:.0f} mm')
                #self.get_logger().info('Requisito de seguranca: movimento permitido')
                msg_parada.data = 'Requisito de seguranca: movimento permitido'
                self.pedido_parada.publish(msg_parada)
                
    def callback_theta(self, msg):
        if self.utilizarThetaEKF:
            novo = msg.data + np.pi
            if abs((novo - self.angulo_centro + np.pi) % (2 * np.pi) - np.pi) > np.pi / 2:
                self.ultima_dist = float('inf')
            self.angulo_centro = novo

def main(args=None):
    rclpy.init(args=args)
    node = SensorLiDAR()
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
