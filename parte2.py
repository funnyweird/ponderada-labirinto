"""Parte 2 - mapeamento do labirinto.

O robo comeca SEM conhecer o mapa. Ele so enxerga as 8 celulas em volta
(topico /culling_games/robot_sensors) e anda com /move_command.

1. Explora o labirinto inteiro com DFS (busca em profundidade), anotando
   cada celula que os sensores mostram. Quando nao tem para onde ir,
   volta pelo mesmo caminho (backtracking) ate achar uma saida nova.
2. Com o mapa criado, calcula a rota ate o alvo com o mesmo BFS da parte 1.
3. Prova que o mapa basta: compara com a rota feita sobre o mapa real
   (/get_map) e depois reinicia o labirinto e executa a rota.

Rodar (com o simulador aberto em outro terminal):
    python3 parte2.py
"""

import csv
import time

import rclpy
from cg_interfaces.msg import RobotSensors
from cg_interfaces.srv import GetMap, MoveCmd, Reset
from rclpy.qos import qos_profile_sensor_data

from parte1 import DIRECOES, achar, bfs, montar_grade

# Os 8 vizinhos que os sensores informam, como (linha, coluna) relativos.
SENSORES = {
    'up': (-1, 0), 'down': (1, 0), 'left': (0, -1), 'right': (0, 1),
    'up_left': (-1, -1), 'up_right': (-1, 1),
    'down_left': (1, -1), 'down_right': (1, 1),
}
CONTRARIO = {'up': 'down', 'down': 'up', 'left': 'right', 'right': 'left'}


class Explorador:
    def __init__(self):
        self.no = rclpy.create_node('parte2')
        self.mapa = {}          # (linha, coluna) relativa ao inicio -> 'f', 'b' ou 't'
        self.pos = (0, 0)       # o robo nao sabe onde esta: o inicio vira a origem
        self.leitura = None
        self.hora_leitura = 0.0
        self.no.create_subscription(RobotSensors, '/culling_games/robot_sensors',
                                    self.ao_ler, qos_profile_sensor_data)
        self.mover_cli = self.no.create_client(MoveCmd, '/move_command')
        self.mapa_cli = self.no.create_client(GetMap, '/get_map')
        self.reset_cli = self.no.create_client(Reset, '/reset')
        for cliente in (self.mover_cli, self.mapa_cli, self.reset_cli):
            cliente.wait_for_service()

    # ---------- comunicacao com o simulador ----------

    def ao_ler(self, msg):
        self.leitura = msg
        self.hora_leitura = time.monotonic()

    def chamar(self, cliente, pedido):
        futuro = cliente.call_async(pedido)
        rclpy.spin_until_future_complete(self.no, futuro)
        return futuro.result()

    def ler_sensores(self):
        """Espera uma leitura nova, publicada depois do ultimo movimento."""
        pedido_em = time.monotonic()
        while self.hora_leitura < pedido_em + 0.03:
            rclpy.spin_once(self.no, timeout_sec=0.05)
        return self.leitura

    def mover(self, direcao):
        pedido = MoveCmd.Request()
        pedido.direction = direcao
        ok = self.chamar(self.mover_cli, pedido).success
        if ok:
            dl, dc = DIRECOES[direcao]
            self.pos = (self.pos[0] + dl, self.pos[1] + dc)
        return ok

    def reiniciar(self):
        """Volta ao mesmo labirinto, com o robo no inicio."""
        pedido = Reset.Request()
        pedido.is_random = False
        self.chamar(self.reset_cli, pedido)
        time.sleep(0.5)  # o simulador aplica o reset no proximo quadro
        self.pos = (0, 0)

    # ---------- 1. exploracao ----------

    def anotar_vizinhos(self):
        leitura = self.ler_sensores()
        self.mapa[self.pos] = 'f'
        for nome, (dl, dc) in SENSORES.items():
            valor = getattr(leitura, nome)
            self.mapa[(self.pos[0] + dl, self.pos[1] + dc)] = valor

    def explorar(self):
        visitadas = {self.pos}
        pilha = []  # direcoes usadas para chegar ate aqui (para voltar)
        passos = 0
        self.anotar_vizinhos()
        while True:
            proxima = None
            for direcao, (dl, dc) in DIRECOES.items():
                vizinho = (self.pos[0] + dl, self.pos[1] + dc)
                # Nao entra no alvo: ao pisar nele o jogo acaba e o robo para.
                if self.mapa.get(vizinho) == 'f' and vizinho not in visitadas:
                    proxima = direcao
                    break
            if proxima is not None:
                self.mover(proxima)
                visitadas.add(self.pos)
                pilha.append(proxima)
                self.anotar_vizinhos()
            elif pilha:
                self.mover(CONTRARIO[pilha.pop()])  # backtracking
            else:
                break  # voltou ao inicio sem nada novo: mapa completo
            passos += 1
        return passos

    # ---------- 2. mapa criado em forma de grade ----------

    def grade_criada(self):
        """Transforma o dicionario em matriz. Celula nunca vista vira parede."""
        linhas = [l for l, _ in self.mapa]
        colunas = [c for _, c in self.mapa]
        l0, c0 = min(linhas), min(colunas)
        grade = [['b'] * (max(colunas) - c0 + 1) for _ in range(max(linhas) - l0 + 1)]
        for (l, c), valor in self.mapa.items():
            grade[l - l0][c - c0] = valor
        grade[-l0][-c0] = 'r'  # o inicio
        return grade


def main():
    rclpy.init()
    exp = Explorador()

    exp.reiniciar()
    print('Explorando sem mapa...')
    passos = exp.explorar()
    grade = exp.grade_criada()
    alvo_visto = achar(grade, 't') is not None
    print(f'Exploracao terminou em {passos} movimentos; {len(exp.mapa)} celulas anotadas.')

    with open('mapa_criado.csv', 'w', newline='') as arquivo:
        csv.writer(arquivo).writerows(grade)
    print('Mapa salvo em mapa_criado.csv')

    if not alvo_visto:
        print('O alvo nao apareceu nos sensores: nao da para calcular a rota.')
    else:
        rota_criada = bfs(grade, achar(grade, 'r'), achar(grade, 't'))

        # Prova 1: a rota no mapa criado e igual a rota no mapa real (parte 1).
        exp.reiniciar()
        real = montar_grade(exp.chamar(exp.mapa_cli, GetMap.Request()))
        rota_real = bfs(real, achar(real, 'r'), achar(real, 't'))
        print(f'Rota pelo mapa criado: {len(rota_criada)} passos')
        print(f'Rota pelo mapa real:   {len(rota_real)} passos')
        print('Rotas identicas!' if rota_criada == rota_real else 'As rotas sao diferentes.')

        # Prova 2: executar a rota do mapa criado leva o robo ate o alvo.
        print('Executando a rota do mapa criado...')
        for direcao in rota_criada:
            pedido = MoveCmd.Request()
            pedido.direction = direcao
            resposta = exp.chamar(exp.mover_cli, pedido)
        chegou = tuple(resposta.robot_pos) == tuple(resposta.target_pos)
        print('Chegou ao alvo!' if chegou else 'Nao chegou ao alvo.')

    exp.no.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
