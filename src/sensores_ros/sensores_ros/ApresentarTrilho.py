import re
import rclpy
import math
from datetime import datetime
import numpy as np

from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, String

from rich.console import Console, Group
from rich.table import Table
from rich.live import Live
from rich.panel import Panel
from rich import box

COMPRIMENTO_TRILHO = 0.9
LARGURA_DESENHO = 40       # caracteres

def ajustarValores(v, casas=3, sufixo=''):
    if v is None or math.isnan(v):
        return '-'
    return f'{v:.{casas}f}{sufixo}'

class TabelaEKF(Node):
    def __init__(self):
        super().__init__('tabela_ekf')
        self.dados = None
        self.parada = None
        self.sentido = 0.0
        #Subscriber
        self.create_subscription(Float64MultiArray, '/ekf/estatisticas', self.ekf_callback, 10)
        self.create_subscription(String, '/lidar/parada', self.parada_callback, 10)
        self.create_subscription(String,'/pose/resumo',self.callback_sentido,10)

        #Tabela ao vivo
        self.console = Console()
        self.live = Live(self._build_table(), refresh_per_second=10, console=self.console)
        self.live.start()

        self.create_timer(0.1, self._atualizar)

    def ekf_callback(self, msg):
        self.dados = msg.data

    def parada_callback(self, msg):
        self.parada = (datetime.now().strftime('%H:%M:%S'), msg.data)

    def callback_sentido(self, msg):
        resultado = re.search(r'sentido=(ida|volta)', msg.data)

        if resultado is None:
            return

        self.sentido = 1.0 if resultado.group(1) == 'ida' else -1.0

    def _desenho(self, s):
        s = max(0.0, min(COMPRIMENTO_TRILHO, s))
        i = round(s / COMPRIMENTO_TRILHO * (LARGURA_DESENHO - 1))
        if self.sentido > 0:
            robo = '▶'
        elif self.sentido < 0:
            robo = '◀'
        else:
            robo = '■'
        trilho = ['─'] * LARGURA_DESENHO
        trilho[i] = f'[bold green]{robo}[/bold green]'
        return '[red]█[/red]' + ''.join(trilho) + '[red]█[/red]'

    def _build_table(self):
        d = self.dados

        #Desenho simples do trilho com o robô
        if d:
            s, v, a = d[0], d[3], d[4]
            fim = f'{COMPRIMENTO_TRILHO:.2f} m'
            escala = '0.00 m'.ljust(LARGURA_DESENHO + 2 - len(fim)) + fim
            texto = (f'{self._desenho(s)}\n{escala}\n\n'
                     f'Posição {s:.2f} m  │  Vel. {v:+.2f} m/s  │  Acel. {a:+.2f} m/s²')
        else:
            texto = 'Aguardando dados do EKF...'
        t0 = Panel(texto, title='Pose do robô', box=box.ROUNDED)

        t1 = Table(title='Estado do EKF', box=box.SIMPLE_HEAVY, expand=True)
        for col, cor in [('s (m)', 'cyan'), ('X (m)', 'green'), ('Y (m)', 'green'),
                         ('Velocidade (m/s)', 'yellow'), ('Aceleração (m/s²)', 'yellow'),
                         ('P (m²)', 'magenta')]:
            t1.add_column(col, style=cor)
        if d:
            t1.add_row(*[ajustarValores(v, 5 if i == 5 else 3) for i, v in enumerate(d[0:6])])
        else:
            t1.add_row(*['-'] * 6)

        t2 = Table(title='Sensores', box=box.SIMPLE_HEAVY, expand=True)
        for col in ['Sensor', 'σ (m)', 'K médio', 'KH total',
                    'Δs total (m)', '% aceitas pelo gate']:
            t2.add_column(col, style='cyan' if col == 'Sensor' else None)

        for nome, ini in [('UWB', 6), ('LiDAR', 11)]:
            if d and len(d) >= ini + 5:
                R, K, KH, ds, ac = d[ini:ini + 5]
                sigma = math.sqrt(R) if not math.isnan(R) else float('nan')
                t2.add_row(nome, ajustarValores(sigma, 3), ajustarValores(K), ajustarValores(KH),
                           ajustarValores(ds, 4), ajustarValores(ac, 1, ' %'))
            else:
                t2.add_row(nome, *['-'] * 5)

        #Última mensagem de parada
        t3 = Table(title='Requisito de segurança (/lidar/parada)',
                   box=box.SIMPLE_HEAVY, expand=True)
        t3.add_column('Hora', style='cyan', width=10)
        t3.add_column('Mensagem')
        if self.parada:
            hora, texto = self.parada
            cor = 'bold red' if 'parada' in texto else 'bold green'
            t3.add_row(hora, f'[{cor}]{texto}[/{cor}]')
        else:
            t3.add_row('-', 'Nenhuma mensagem recebida')

        return Group(t0, t1, t2, t3)

    def _atualizar(self):
        self.live.update(self._build_table())

    def destroy_node(self):
        self.live.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TabelaEKF()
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