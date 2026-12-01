import math
import numpy as np
import matplotlib.pyplot as plt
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
        self.Limite_Parar = 100
        self.Limite_Continuar = self.Limite_Parar + 20
        self.contador = 0
        self.angulo_centro = np.pi
        self.utilizarThetaEKF = True
        self.declare_parameter('angulo_abertura_deg', 2)

        #Última varredura recebida (o gráfico é desenhado por outro timer)
        self.novo_scan = False
        self.ultimo_scan = None

        #Abre gráfico interativo das distâncias do LiDAR
        plt.ion()
        self.fig = plt.figure(figsize=(7, 7))
        self.ax = self.fig.add_subplot(111, projection="polar")
        self.fig.subplots_adjust(bottom=0.25)
        self.ax.set_theta_zero_location("S")
        #Sentido anti-horário
        self.ax.set_theta_direction(1)
        self.ax.set_rmax(50000) 
        self.rmax_atual = 50000
        self.ax.set_title("Distâncias do LiDAR (mm)")
        self.texto_min = self.fig.text(0.5, 0.02, "Setor mín: --", ha="center", fontsize=14, color='red')
        self.texto_max = self.fig.text(0.5, 0.05, "Setor máx: --", ha="center", fontsize=14, color='red')
        self.texto_min_tot = self.fig.text(0.5, 0.08, "Total mín: --", ha="center", fontsize=14, color='tab:blue')
        self.texto_max_tot = self.fig.text(0.5, 0.11, "Total máx: --", ha="center", fontsize=14, color='tab:blue')

        
        self.pontos_fora = self.ax.scatter([], [], s=6, c='tab:blue')
        self.pontos_setor = self.ax.scatter([], [], s=6, c='red')

        #Publisher / Subscriber

        self.create_subscription(LaserScan, '/scan', self.callback_sensor, qos_profile_sensor_data)

        self.create_subscription(Float64, '/ekf/theta', self.callback_theta, 10)

        self.pub_dist = self.create_publisher(Float64, '/lidar/distance', 10)

        self.pub_lasers_validos = self.create_publisher(Float64MultiArray, '/lidar/lasers', 10)

        self.pedido_parada = self.create_publisher(String, '/lidar/parada', 10)

        self.timer = self.create_timer(0.1, self.atualizar_grafico)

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

            #Caso não tenha nenhum leitura válida
            if not np.any(validos):
                return

            ang_v = angulos[validos]
            dist_v = distancias[validos] * 1000
            setor_v = no_setor[validos]
            rel_v = diff[validos]
                        
            self.ultimo_scan = (ang_v, dist_v, setor_v)
            self.novo_scan = True
            self.contador += 1

            lasers = Float64MultiArray()
            lasers.data = np.column_stack((rel_v[setor_v], dist_v[setor_v] / 1000.0)).flatten().tolist()
            self.pub_lasers_validos.publish(lasers)

            if setor_v.any():
                distancias_lasers = dist_v[setor_v]
            else:
                distancias_lasers = dist_v
                return

            dist_min = float(distancias_lasers.min())
      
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
            self.angulo_centro = msg.data + np.pi

    def atualizar_grafico(self):
        if not plt.fignum_exists(self.fig.number):
            self.get_logger().info('Janela do grafico fechada.')
            rclpy.shutdown()
            return

        if self.novo_scan and self.ultimo_scan is not None:
            self.novo_scan = False
            angulos, dists, setor = self.ultimo_scan

            novo_rmax = max(math.ceil(dists.max() / 1000) * 1000, 1000)
            if novo_rmax != self.rmax_atual:
                self.rmax_atual = novo_rmax
                self.ax.set_rmax(novo_rmax)

            d_setor = dists[setor] if setor.any() else dists
            self.texto_min.set_text(f"Setor mín: {d_setor.min():.0f} mm")
            self.texto_max.set_text(f"Setor máx: {d_setor.max():.0f} mm")
            self.texto_min_tot.set_text(f"Total mín: {dists.min():.0f} mm")
            self.texto_max_tot.set_text(f"Total máx: {dists.max():.0f} mm")

            self.pontos_setor.set_offsets(np.c_[angulos[setor], dists[setor]])
            self.pontos_fora.set_offsets(np.c_[angulos[~setor], dists[~setor]])

        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def destroy_node(self):
        plt.close('all')
        super().destroy_node()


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
