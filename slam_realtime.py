import pygame
import numpy as np
from breezyslam.algorithms import RMHC_SLAM
from breezyslam.sensors import Laser
from driver_lidar import LidarLD19

# --- CONFIGURAÇÕES ---
MAP_SIZE_PIXELS = 600 
MAP_SIZE_METERS = 15 
LARGURA_TELA = 800
ALTURA_TELA = 800

pygame.init()
tela = pygame.display.set_mode((LARGURA_TELA, ALTURA_TELA))
pygame.display.set_caption("SLAM em Tempo Real")

# Inicializa SLAM e Sensor
lidar_model = Laser(scan_size=360, scan_rate_hz=10, detection_angle_degrees=360, distance_no_detection_mm=12000)
slam = RMHC_SLAM(lidar_model, MAP_SIZE_PIXELS, MAP_SIZE_METERS)
lidar_hardware = LidarLD19()

trajetoria = []
clock = pygame.time.Clock()
font = pygame.font.SysFont("Arial", 18)

print("Mapeando... Mova o sensor DEVAGAR.")
running = True

while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    # 1. Lê Scanner
    scan_data = lidar_hardware.get_360_scan()

    # 2. Atualiza SLAM
    slam.update(scan_data)
    pos_x, pos_y, theta = slam.getpos()
    trajetoria.append((pos_x, pos_y))

    # 3. Desenha Mapa
    map_bytes = bytearray(MAP_SIZE_PIXELS * MAP_SIZE_PIXELS)
    slam.getmap(map_bytes)
    
    np_map = np.array(map_bytes).reshape((MAP_SIZE_PIXELS, MAP_SIZE_PIXELS))
    # Cria imagem cinza (R=G=B)
    image_data = np.dstack((np_map, np_map, np_map)).astype(np.uint8)

    surface_mapa = pygame.surfarray.make_surface(image_data)
    surface_mapa = pygame.transform.scale(surface_mapa, (LARGURA_TELA, ALTURA_TELA))
    surface_mapa = pygame.transform.rotate(surface_mapa, -90)
    
    tela.fill((30, 30, 30))
    tela.blit(surface_mapa, (0, 0))

    # Texto de status
    texto = font.render(f"X={pos_x:.1f} Y={pos_y:.1f} Ang={theta:.1f}", True, (0, 255, 0))
    tela.blit(texto, (10, 10))

    pygame.display.flip()

lidar_hardware.close()
pygame.quit()
