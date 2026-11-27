"""Parte 1 - navegacao com mapa.

1. Pede o mapa inteiro ao simulador (servico /get_map).
2. Acha a rota mais curta do robo ('r') ate o alvo ('t') com BFS.
3. Manda o robo andar, um passo por vez (servico /move_command).

Rodar (com o simulador aberto em outro terminal):
    python3 parte1.py
"""

from collections import deque

import rclpy
from cg_interfaces.srv import GetMap, MoveCmd

# Cada direcao muda a posicao (linha, coluna) do robo assim:
DIRECOES = {
    'up': (-1, 0),
    'down': (1, 0),
    'left': (0, -1),
    'right': (0, 1),
}


def montar_grade(resposta):
    """O mapa chega 'achatado' (uma lista so). Aqui ele volta a ser uma matriz."""
    linhas, colunas = resposta.occupancy_grid_shape
    celulas = list(resposta.occupancy_grid_flattened)
    return [celulas[i * colunas:(i + 1) * colunas] for i in range(linhas)]


def achar(grade, valor):
    for i, linha in enumerate(grade):
        for j, celula in enumerate(linha):
            if celula == valor:
                return (i, j)
    return None


def bfs(grade, inicio, alvo):
    """Busca em largura: explora o labirinto em 'ondas' a partir do inicio.

    Como todo passo custa 1, a primeira vez que a onda encosta no alvo
    e pelo caminho mais curto. Devolve a lista de direcoes ('up', 'right'...).
    """
    fila = deque([inicio])
    veio_de = {inicio: None}  # celula -> (celula anterior, direcao usada)

    while fila:
        atual = fila.popleft()
        if atual == alvo:
            break
        for direcao, (dl, dc) in DIRECOES.items():
            vizinho = (atual[0] + dl, atual[1] + dc)
            dentro = 0 <= vizinho[0] < len(grade) and 0 <= vizinho[1] < len(grade[0])
            if dentro and grade[vizinho[0]][vizinho[1]] != 'b' and vizinho not in veio_de:
                veio_de[vizinho] = (atual, direcao)
                fila.append(vizinho)

    if alvo not in veio_de:
        return None  # nao tem caminho

    # Volta do alvo ate o inicio seguindo 'veio_de', depois inverte.
    caminho = []
    celula = alvo
    while veio_de[celula] is not None:
        anterior, direcao = veio_de[celula]
        caminho.append(direcao)
        celula = anterior
    caminho.reverse()
    return caminho


def chamar(no, cliente, pedido):
    """Chama um servico e espera a resposta."""
    futuro = cliente.call_async(pedido)
    rclpy.spin_until_future_complete(no, futuro)
    return futuro.result()


def main():
    rclpy.init()
    no = rclpy.create_node('parte1')
    cliente_mapa = no.create_client(GetMap, '/get_map')
    cliente_mover = no.create_client(MoveCmd, '/move_command')
    cliente_mapa.wait_for_service()
    cliente_mover.wait_for_service()

    grade = montar_grade(chamar(no, cliente_mapa, GetMap.Request()))
    inicio, alvo = achar(grade, 'r'), achar(grade, 't')
    caminho = bfs(grade, inicio, alvo)

    if caminho is None:
        print('Nao existe caminho ate o alvo.')
    else:
        print(f'Rota mais curta: {len(caminho)} passos')
        print(' '.join(caminho))
        for direcao in caminho:
            pedido = MoveCmd.Request()
            pedido.direction = direcao
            resposta = chamar(no, cliente_mover, pedido)
            if not resposta.success:
                print(f'O robo nao conseguiu ir para {direcao}.')
                break
        print('Chegou!' if resposta.success else 'Parou antes do alvo.')

    no.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
