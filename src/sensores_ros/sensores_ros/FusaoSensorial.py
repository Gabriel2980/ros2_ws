#!/usr/bin/env python3
import numpy as np
import rclpy

from rclpy.node import Node
from visualization_msgs.msg import Marker
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

from geometry_msgs.msg import PoseStamped, Point, Quaternion
from std_msgs.msg import Float64, Float64MultiArray, String

from tf_transformations import quaternion_from_euler

Pontos_Trilho = [ (0.35, 0.0), (2.0, 0.0), (3.6, 1.5), (3.6, 2.8)
]

#Posição da âncora UWB (m)
Ponto_Ancora = (0.08, 0.0)
#Posição inicial do trem no trilho (m)
S0 = 0.01

#Constantes Sensores
ObstaculoLidar = [((0.0, -0.405), (0.0, 0.348)), ((3.377, 2.827), (4.224, 2.827)), ((4.224, -0.44), (4.224, 2.827))]
R_UWB = 0.10 ** 2
R_LIDAR = 0.05 ** 2

class Rail:
    def __init__(self, pontos):
        self.caminho = np.asarray(pontos, float)
        seg = np.linalg.norm(np.diff(self.caminho, axis=0), axis=1)
        self.s_acum = np.concatenate(([0.0], np.cumsum(seg)))
        self.L = self.s_acum[-1]
    
    def ajusta(self, s):
        return float(np.clip(s, 0.0, self.L))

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
        self.trilhos = Rail(Pontos_Trilho)
        self.ancora = np.array(Ponto_Ancora, dtype=float)

        ########## inicializando variáveis ##########
        self.dT = 0.1

        self.x = np.array([[S0], [0.0]])      # [posição no trilho, velocidade]
        self.P = np.array([[1.0, 0.0], [0.0, 0.25]])

        sigma_a = 0.3                         # aceleração esperada (m/s²)
        G = np.array([[self.dT ** 2 / 2], [self.dT]])
        self.Q = G @ G.T * sigma_a ** 2

        self.F = np.array([[1.0, self.dT], [0.0, 1.0]])
        self.I = np.eye(2)

        self.rejeitadas = 0

        self.z_uwb = None
        self.z_lidar = None

        self.sentido = 1
        self.s_ref = None
        self.cont_inversao = 0

        #############################################

        #Ruído, K, KH, ds, aceitas
        self.status = {
            'UWB':   [R_UWB, None, None, None, None],
            'LiDAR': [R_LIDAR, None, None, None, None],
        }
        
        self.v = 0.0
        self.a = 0.0
        
        qos = QoSProfile(depth=10)
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL

        #Publisher / Subscriber

        self.timer = self.create_timer(self.dT,self.timer_callback)

        self.create_subscription(Float64, '/uwb/distance', self.uwb_callback, 10)

        self.create_subscription(Float64MultiArray, '/lidar/lasers', self.lidar_callback, 10)

        self.publisher_ancora = self.create_publisher(Point, '/ekf/ancora', qos)

        self.publisher_marcador = self.create_publisher(Marker, '/marcadores', qos)

        self.publisher_pose = self.create_publisher(PoseStamped, '/pose', 10)

        self.pub_theta = self.create_publisher(Float64, '/ekf/theta', 10)

        self.publisher_status = self.create_publisher(Float64MultiArray, '/ekf/estatisticas', 10)

        self.pub_resumo = self.create_publisher(String, '/pose/resumo', 10)
        self.timer_resumo = self.create_timer(0.5, self.publica_resumo)

        #Âncora 
        self.publish_ancora()

        #Trilho
        self.publish_linha(self.trilhos.caminho,'trilho', 1,(1.0, 0.0, 1.0),0.01 )

        #Obstáculo
        for i, obstaculos in enumerate(ObstaculoLidar):
            self.publish_linha(obstaculos,'obstaculo', 2+i,(0.0, 1.0, 0.0),0.03)

    def publish_linha(self, pontos, ns, id, cor, largura):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = largura
        m.color.r, m.color.g, m.color.b = cor
        m.color.a = 1.0
        for x, y in pontos:
            m.points.append(Point(x=float(x), y=float(y), z=0.0))
        self.publisher_marcador.publish(m)

    def publish_ancora(self):
        msg = Point(x=float(self.ancora[0]), y=float(self.ancora[1]), z=0.0)
        self.publisher_ancora.publish(msg)

    def publica_resumo(self):
        s = float(self.x[0, 0])
        px, py = self.trilhos.ponto(s)
        theta = np.degrees(self.rumo(s))
        sigma_s = np.sqrt(self.P[0, 0])
        sentido = 'ida' if self.sentido > 0 else 'volta'

        msg = String()
        msg.data = (f'x={px:.4f} m  y={py:.4f} m  theta={theta:.0f} graus  '
                    f's={s:.4f} m  v={self.v:.2f} m/s  '
                    f'incerteza={sigma_s * 100:.1f} cm  sentido={sentido}')
        self.pub_resumo.publish(msg)

    #Distância UWB callback
    def uwb_callback(self, msg):
        self.z_uwb = msg.data

    def lidar_callback(self, msg):

        d = np.array(msg.data, dtype=float)

        if len(d) == 0 or len(d) % 2 != 0:
            self.z_lidar = None
            return

        self.z_lidar = d.reshape(-1, 2)

    def rumo(self, s):
        s = min(float(s), self.trilhos.L - 0.02)
        dx, dy = self.trilhos.ponto(s + 0.02) - self.trilhos.ponto(s)
        if self.sentido < 0:      # voltando: gira 180°
            dx, dy = -dx, -dy
        return float(np.arctan2(dy, dx))

    def atualiza_sentido(self, s):
        if self.s_ref is None:
            self.s_ref = s

        if self.sentido * (s - self.s_ref) > 0:
            self.s_ref = s                       # continua avançando no mesmo sentido

        recuou = self.sentido * (s - self.s_ref) < -0.25         # metros
        vel_contraria = self.sentido * self.x[1, 0] < -0.03      # m/s
        self.cont_inversao = self.cont_inversao + 1 if recuou and vel_contraria else 0

        if self.cont_inversao >= 5:              # 5 ciclos = 0,5 s
            self.sentido *= -1
            self.s_ref = s
            self.cont_inversao = 0
            self.get_logger().info(f'Sentido invertido em s = {s:.2f} m')

    def monta_pose(self, s, theta):
        px, py = self.trilhos.ponto(s)

        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position = Point(x=float(px), y=float(py), z=0.0)
        qx, qy, qz, qw = quaternion_from_euler(0, 0, theta)
        msg.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
        return msg

    #Executando nó
    def timer_callback(self):

        #Monta as medições: UWB (se houver) + feixes do LiDAR (se houver)
        z, R, nomes = [], [], []
        phis = np.array([])
        usa_uwb = self.z_uwb is not None

        if usa_uwb:
            z.append(self.z_uwb)
            R.append(R_UWB)
            nomes.append('UWB')

        if self.z_lidar is not None:
            passo = max(1, len(self.z_lidar) // 36)
            phis = self.z_lidar[::passo, 0]
            for distancia in self.z_lidar[::passo, 1]:
                z.append(distancia)
                R.append(R_LIDAR)
                nomes.append('LiDAR')

        self.z_uwb = None
        self.z_lidar = None

        u = 0.0
        self.x, self.P = self.EKF(self.x, self.P, u, np.array(z).reshape(-1, 1), np.array(R), np.array(nomes), phis, usa_uwb)

        s = self.x[0, 0]
        self.atualiza_sentido(s)
        theta = self.rumo(s)
        self.pub_theta.publish(Float64(data=float(theta)))
        self.publisher_pose.publish(self.monta_pose(s, theta))

        v_nova = float(self.x[1, 0])
        self.a = (v_nova - self.v) / self.dT
        self.v = v_nova
        self.publicar_status(s)

    #medições esperadas na posição s, na mesma ordem de z
    def h(self, s, phis, usa_uwb):
        hx = []
        if usa_uwb:
            hx.append(np.linalg.norm(self.trilhos.ponto(s) - self.ancora))
        if len(phis):
            hx.extend(self.h_lidar(s, phis))
        return np.array(hx).reshape(-1, 1)

    def f(self, x, u):
        return self.limita(self.F @ x)

    def h_lidar(self, s, phis):
        p = self.trilhos.ponto(s)

        # Direção dos feixes no referencial do mapa
        ang = self.rumo(s) + np.asarray(phis)
        d = np.stack([np.cos(ang), np.sin(ang)])

        # Inicializa as distâncias como inválidas
        distancias = np.full(len(phis), np.inf)

        # Percorre todos os obstáculos
        for obstaculo in ObstaculoLidar:

            A, B = np.array(obstaculo, dtype=float)
            e = B - A
            ap = A - p

            den = d[0] * e[1] - d[1] * e[0]

            with np.errstate(divide='ignore', invalid='ignore'):
                #Distância ao longo do feixe
                t = (ap[0] * e[1] - ap[1] * e[0]) / den

                #Posição da interseção no segmento
                u = (ap[0] * d[1] - ap[1] * d[0]) / den

            #Verifica se a interseção é válida
            bate = (
                (np.abs(den) > 1e-9) &
                (t > 0) &
                (u >= 0) &
                (u <= 1)
            )

            #Guarda a menor distância encontrada
            distancias = np.minimum(
                distancias,
                np.where(bate, t, np.inf)
            )

        # Feixes sem interseção recebem NaN
        distancias[~np.isfinite(distancias)] = np.nan

        return distancias


    #atualização
    def EKF(self, x, P, u, z, R, nomes, phis, usa_uwb):

        #Predição
        x = self.f(x, u)
        P = self.F @ P @ self.F.T + self.Q

        if len(z) == 0:
            return [x, P]

        #Jacobiana numérica (a velocidade não é medida: segunda coluna é zero)
        s, eps = x[0, 0], 1e-3
        s1, s2 = self.trilhos.ajusta(s + eps), self.trilhos.ajusta(s - eps)
        hx = self.h(s, phis, usa_uwb)
        H = np.zeros((len(z), 2))
        H[:, 0] = ((self.h(s1, phis, usa_uwb) - self.h(s2, phis, usa_uwb)) / (s1 - s2))[:, 0]
        y = z - hx

        #Gating: descarta medições inválidas ou incompatíveis
        S_individual = H[:, 0] ** 2 * P[0, 0] + R
        ok = np.isfinite(y[:, 0]) & np.isfinite(H[:, 0])
        ok &= np.abs(H[:, 0]) < 5.0
        ok &= y[:, 0] ** 2 / S_individual <= 9.0

        #Lista: [0]=R, [1]=K, [2]=KH, [3]=ds, [4]=aceitas
        uwb = nomes == 'UWB'
        lidar = nomes == 'LiDAR'

        if uwb.any():
            self.status['UWB'][1:] = [None, None, None, float(100 * ok[uwb].mean())]
        if lidar.any():
            self.status['LiDAR'][1:] = [None, None, None, float(100 * ok[lidar].mean())]

        if not ok.any():
            self.rejeitadas += 1
            #Caso o filtro se perder
            if self.rejeitadas >= 3:
                P = P + np.diag([0.5, 0.1])
                self.rejeitadas = 0
            return [x, P]
        self.rejeitadas = 0

        H, y, R, nomes = H[ok], y[ok], R[ok], nomes[ok]

        #Correção
        S = H @ P @ H.T + np.diag(R)
        K = P @ H.T @ np.linalg.inv(S)
        dx = K @ y

        x = x + dx
        x = self.limita(x)
        P = (self.I - K @ H) @ P

        self.salvar_status('UWB', nomes == 'UWB', H, K, y)
        self.salvar_status('LiDAR', nomes == 'LiDAR', H, K, y)

        return [x, P]

    def salvar_status(self, sensor, filtro, H, K, y):
        if not filtro.any():
            return

        k = K[0, filtro]
        st = self.status[sensor]
        st[1] = float(k.mean())
        st[2] = float(k @ H[filtro, 0])    # KH total
        st[3] = float(k @ y[filtro, 0])    # ds total

    def limita(self, x):
        s, v = x[0, 0], x[1, 0]
        if (s <= 0 and v < 0) or (s >= self.trilhos.L and v > 0):
            #Para de acumular velocidade na ponta
            x[1, 0] = 0.0
        x[0, 0] = self.trilhos.ajusta(s)
        return x

    def publicar_status(self, s):
        px, py = self.trilhos.ponto(s)

        estado = [s, px, py, self.v, self.a, self.P[0, 0]]
        uwb = self.status['UWB']
        lidar = self.status['LiDAR']

        msg = Float64MultiArray()
        msg.data = np.array(estado + uwb + lidar, dtype=float).tolist()
        self.publisher_status.publish(msg)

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