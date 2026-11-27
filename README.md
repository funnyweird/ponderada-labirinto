# Ponderada: Desafio de Navegação Autônoma (labirinto)

**Aluno:** Paulo Victor Batista de Souza · Turma 2026-2B-T16 · Módulo 8 (Navegação autônoma)

Solução das duas partes do desafio no simulador **Culling Games** ([rmnicola/culling_games](https://github.com/rmnicola/culling_games)). As instruções originais do simulador estão em [README_simulador.md](README_simulador.md).

| Arquivo | O que faz |
| --- | --- |
| [`parte1.py`](parte1.py) | Parte 1: pega o mapa pronto (`/get_map`), acha a rota mais curta com **BFS** e conduz o robô até o alvo. |
| [`parte2.py`](parte2.py) | Parte 2: explora o labirinto **sem mapa** com **DFS + backtracking**, monta o mapa e prova que ele reproduz a rota da parte 1. |
| [`mapa_criado.csv`](mapa_criado.csv) | Mapa gerado pela parte 2 numa execução real (mesmo formato dos mapas do simulador). |

## Parte 1: navegação com mapa

O labirinto é uma grade de células. Cada célula livre (`f`) vira um **vértice** de um grafo, ligado por **arestas** às vizinhas de cima, baixo, esquerda e direita. Paredes (`b`) não entram no grafo.

Como todo passo custa o mesmo, a rota mais curta sai de uma **busca em largura (BFS)**:

1. Começa na célula do robô (`r`) e coloca-a numa fila.
2. Tira a primeira célula da fila e coloca na fila as vizinhas livres ainda não vistas, anotando em `veio_de` de qual célula e por qual direção cada uma foi alcançada.
3. Repete até alcançar o alvo (`t`). A busca avança em "ondas" (1 passo, 2 passos, ...), então a primeira vez que encosta no alvo é pelo caminho mínimo.
4. Refaz o caminho de trás para frente usando `veio_de` e envia as direções, uma por vez, pelo serviço `/move_command`.

Complexidade: O(V + E), em que V é o número de células livres e E o de ligações entre elas.

## Parte 2: mapeamento do labirinto

O robô começa sem conhecer o mapa. A cada posição ele lê o tópico `/culling_games/robot_sensors`, que mostra as 8 células em volta, e anota tudo num mapa próprio. A posição é contada a partir do início, que vira a origem (0, 0), somando os movimentos que deram certo.

**Exploração por busca em profundidade (DFS) com backtracking:**

1. Se existe uma vizinha livre ainda não visitada, o robô vai até ela e guarda a direção numa pilha.
2. Se não existe (beco sem saída), ele desfaz o último movimento da pilha, voltando pelo mesmo caminho.
3. Quando a pilha esvazia, ele voltou ao início sem nada novo: o labirinto inteiro foi visitado.

O robô **não pisa no alvo** durante a exploração, porque o simulador encerra o jogo quando isso acontece; o alvo só é anotado ao aparecer nos sensores. Células nunca vistas contam como parede.

**Prova de que o mapa criado é suficiente:**

1. Roda o mesmo BFS da parte 1 sobre o mapa criado.
2. Compara essa rota com a rota calculada sobre o mapa real (`/get_map`).
3. Reinicia o labirinto (`/reset`) e executa a rota do mapa criado, conferindo que o robô chega ao alvo.

### Resultado de uma execução

```
Explorando sem mapa...
Exploracao terminou em 780 movimentos; 841 celulas anotadas.
Mapa salvo em mapa_criado.csv
Rota pelo mapa criado: 102 passos
Rota pelo mapa real:   102 passos
Rotas identicas!
Executando a rota do mapa criado...
Chegou ao alvo!
```

### Problema encontrado: leitura atrasada dos sensores

Na primeira versão, a rota do mapa criado tinha 101 passos (contra 102 do mapa real) e batia numa parede. O simulador publica os sensores a cada 10 ms e as mensagens ficavam numa fila: depois de um movimento, o programa às vezes usava uma leitura de **antes** do movimento e anotava paredes no lugar errado, criando um atalho que não existe.

Correções:
- assinatura com fila de tamanho 1 (`KEEP_LAST`, `depth=1`), guardando só a leitura mais recente;
- depois de cada movimento, esperar 50 ms e descartar a primeira leitura recebida;
- se o robô bater numa parede que o mapa dava como livre, corrigir a anotação e seguir.

## Como rodar

O ROS 2 Jazzy foi instalado só na pasta do projeto com o [pixi](https://pixi.sh) e o canal RoboStack (configuração em `pixi.toml`), sem precisar de `sudo`.

```bash
# instalar o ambiente (uma vez)
curl -fsSL https://pixi.sh/install.sh | sh
pixi install

# compilar o simulador
pixi shell
colcon build
source install/setup.bash

# terminal 1: simulador
ros2 run cg maze

# terminal 2 (pixi shell + source install/setup.bash)
python3 parte1.py
python3 parte2.py
```
