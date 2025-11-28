import pygame
import math
from driver_lidar import LidarLD19  # Importa sua classe do outro arquivo

# --- CONFIGURAÇÕES DA TELA ---
LARGURA, ALTURA = 800, 800
CENTRO_X, CENTRO_Y = LARGURA // 2, ALTURA // 2
# Escala: Quantos pixels representam 1mm?
# Se SCALE = 0.1, então 1000mm (1 metro) será desenhado a 100 pixels do centro.
# Aumente para "zoom in", diminua para "zoom out".
SCALE = 0.15 

# Cores (RGB)
PRETO = (0, 0, 0)
VERMELHO = (255, 0, 0)
VERDE = (0, 255, 0)
AZUL_CLARO = (0, 100, 255)

# --- INICIALIZAÇÃO ---
pygame.init()
tela = pygame.display.set_mode((LARGURA, ALTURA))
pygame.display.set_caption("Radar LiDAR em Tempo Real")
relogio = pygame.time.Clock()

# Inicializa a conexão com o sensor
try:
    lidar = LidarLD19() # Tenta conectar na /dev/ttyUSB0
    print("Sensor conectado. Iniciando visualização...")
except Exception as e:
    print(f"Erro ao conectar no LiDAR: {e}")
    exit()

# Buffer para armazenar os pontos de UMA volta completa (aproximado)
# O sensor manda pacotes pequenos. Precisamos juntar vários para formar uma imagem.
buffer_pontos = []
MAX_PONTOS_BUFFER = 700 # Guarda os últimos 700 pontos (aprox. 1.5 voltas)

running = True

# --- LOOP PRINCIPAL (Onde a mágica acontece) ---
while running:
    # 1. Verifica se clicou no X da janela para fechar
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    # 2. Lê novos dados do sensor
    novos_dados = lidar.read_data() # Recebe lista de [(angulo, dist), ...]
    
    # Adiciona os novos dados ao nosso buffer
    if novos_dados:
        buffer_pontos.extend(novos_dados)
        # Mantém o buffer num tamanho fixo para não encher a memória
        if len(buffer_pontos) > MAX_PONTOS_BUFFER:
            buffer_pontos = buffer_pontos[-MAX_PONTOS_BUFFER:]

    # 3. Limpa a tela (pinta de preto) para o próximo frame
    tela.fill(PRETO)

    # 4. Desenha referências
    # Desenha o robô no centro (um círculo verde)
    pygame.draw.circle(tela, VERDE, (CENTRO_X, CENTRO_Y), 8)
    # Desenha uma linha indicando a "FRENTE" do robô (ângulo 0)
    pygame.draw.line(tela, AZUL_CLARO, (CENTRO_X, CENTRO_Y), (CENTRO_X + 50, CENTRO_Y), 2)
    # Desenha círculos de distância (ex: 1 metro, 2 metros)
    pygame.draw.circle(tela, AZUL_CLARO, (CENTRO_X, CENTRO_Y), int(1000 * SCALE), 1) # 1 metro
    pygame.draw.circle(tela, AZUL_CLARO, (CENTRO_X, CENTRO_Y), int(2000 * SCALE), 1) # 2 metros

    # 5. Desenha os pontos do LiDAR
    for angle_deg, distance_mm in buffer_pontos:
        if distance_mm > 0:
            # --- A MATEMÁTICA POLAR PARA CARTESIANA ---
            # O Python usa radianos para trig, não graus.
            # Negativamos o ângulo porque no Pygame o Y cresce para baixo,
            # então precisamos inverter o sentido de rotação para ficar intuitivo.
            angle_rad = math.radians(-angle_deg)
            
            # Calcula a posição X e Y real em relação ao centro
            x_real = distance_mm * math.cos(angle_rad)
            y_real = distance_mm * math.sin(angle_rad)
            
            # Transforma para pixels na tela:
            # - Soma o CENTRO para mover o (0,0) para o meio da tela.
            # - Multiplica pela SCALE para ajustar o zoom.
            # - Inverte o Y (CENTRO_Y - ...) porque no Pygame o Y=0 é no topo.
            x_screen = CENTRO_X + int(x_real * SCALE)
            y_screen = CENTRO_Y - int(y_real * SCALE)
            
            # Desenha um pequeno círculo vermelho no ponto detectado
            # Se o ponto estiver dentro da tela
            if 0 < x_screen < LARGURA and 0 < y_screen < ALTURA:
                pygame.draw.circle(tela, VERMELHO, (x_screen, y_screen), 2)

    # 6. Atualiza a tela com tudo que desenhamos
    pygame.display.flip()
    
    # Limita a 60 frames por segundo para não fritar a CPU do PC
    relogio.tick(60)

# Fecha a conexão e a janela ao sair
lidar.ser.close()
pygame.quit()
