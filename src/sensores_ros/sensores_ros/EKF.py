#!/usr/bin/env python3
import numpy as np

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

from geometry_msgs.msg import PoseStamped, Point, Quaternion
from std_msgs.msg import Float64

from tf_transformations import quaternion_from_euler

Pontos_Trilho = [ (0.0, 0.0), (2.0, 0.0), (3.6, 1.5), (3.6, 2.8)
]

#True se o trilho for um loop
Trilho_Loop = False
#Posição da âncora UWB (m)
Ponto_Ancora = (0.0, 0.0)
#Posição inicial do trem no trilho (m)
S0 = 1.0


class Rail:
    def __init__(self, pontos, loop):
        self.loop = loop
        caminho = np.asarray(pontos, float)
        if loop:
            caminho = np.vstack([caminho, caminho[0]])

        self.caminho = caminho

        seg = np.linalg.norm(np.diff(caminho, axis=0), axis=1)
        self.s_acum = np.concatenate(([0.0], np.cumsum(seg)))   # "régua" do trilho
        self.L = self.s_acum[-1]

    
    def ajusta(self, s):
        return s % self.L if self.loop else float(np.clip(s, 0.0, self.L))

    def ponto(self, s):
        s = self.ajusta(s)
        return np.array([np.interp(s, self.s_acum, self.caminho[:, 0]),
                         np.interp(s, self.s_acum, self.caminho[:, 1])])

class EKF(Node):

    # Inicializando nó
    def __init__(self):
        super().__init__('EKF')
        self.get_logger().info('Inicializando o nó!')

        #Iniciando Trilho e Âncora no mapa
        self.trilhos = Rail(Pontos_Trilho, Trilho_Loop)
        self.ancora = np.array(Ponto_Ancora, dtype=float)

        ########## inicializando variáveis ##########
        self.dT = 1.0
        
        self.x = np.array([[S0]])
        self.u = None
        self.P = np.array([[1.0]])
        self.Q = np.array([[0.05 ** 2]])
        self.z = None
        self.R = np.array([[0.05 ** 2]])

        #############################################

        #Publisher / Subscriber

        self.timer = self.create_timer(self.dT,self.timer_callback)

        self.create_subscription(Float64, '/uwb/distance', self.subscriber_callback, 10)

        qos_ancora = QoSProfile(depth=1)
        qos_ancora.reliability = QoSReliabilityPolicy.RELIABLE
        qos_ancora.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self.publisher_ancora = self.create_publisher(Point, '/uwb/ancora', qos_ancora)
        self.publish_ancora()

        self.publisher_pose = self.create_publisher(PoseStamped, '/pose', 10)

        self.publisher_trilho = self.create_publisher(Marker, '/caminho_trilho', 1)

    def publish_trilho(self):
        marcador = Marker()
        
        marcador.header.frame_id = 'map'
        marcador.header.stamp = self.get_clock().now().to_msg()

        marcador.ns = 'trilho'
        marcador.id = 1
        marcador.type = Marker.LINE_STRIP
        marcador.action = Marker.ADD
        marcador.pose.orientation.w = 1.0
        
        marcador.scale.x = 0.05
        marcador.color.r = 1.0
        marcador.color.g = 0.0
        marcador.color.b = 1.0
        marcador.color.a = 1.0

        for x, y in self.trilhos.caminho:
            marcador.points.append(Point(x=float(x), y=float(y), z=0.0))

        self.publisher_trilho.publish(marcador)

    def publish_ancora(self):
        msg = Point(x=float(self.ancora[0]), y=float(self.ancora[1]), z=0.0)
        self.publisher_ancora.publish(msg)

    #Distância UWB callback
    def subscriber_callback(self, msg):
        self.z = np.array([[msg.data]])

    
    def rumo(self, s):
        if not self.trilhos.loop:
            s = min(float(s), self.trilhos.L - 0.02)
        dx, dy = self.trilhos.ponto(s + 0.02) - self.trilhos.ponto(s)
        return float(np.arctan2(dy, dx))


    def monta_pose(self, s):
        px, py = self.trilhos.ponto(s)
        theta = self.rumo(s)

        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position = Point(x=float(px), y=float(py), z=0.0)
        qx, qy, qz, qw = quaternion_from_euler(0, 0, theta)
        msg.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
        return msg

    # Executando
    def timer_callback(self):        
        self.x, self.P = self.ekf_algorithm(self.x,self.P,self.u,self.z,self.Q,self.R)
        self.z = None

        self.publisher_pose.publish(self.monta_pose(self.x[0, 0]))
        self.publish_trilho()

    def h(self, s):
    #distância que o UWB mediria se o trem estivesse em s
        return np.linalg.norm(self.trilhos.ponto(s) - self.ancora)

    def ekf_algorithm(self, x, P, u, z, Q, R):
        #Predição
        x_pred = x.copy()
        P_pred = P + Q
        if z is None:
            return x_pred, P_pred

        #Atualização
        s = x_pred[0, 0]
        eps = 1e-3
        H = np.array([[(self.h(s + eps) - self.h(s - eps)) / (2 * eps)]])   # dh/ds numérico

        y = z - np.array([[self.h(s)]])
        S = H @ P_pred @ H.T + R
        K = P_pred @ H.T @ np.linalg.inv(S)

        x_new = x_pred + K @ y
        x_new[0, 0] = self.trilhos.ajusta(x_new[0, 0])
        P_new = (np.eye(1) - K @ H) @ P_pred
        return x_new, P_new

def main(args=None):
    rclpy.init(args=args)
    node = EKF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()