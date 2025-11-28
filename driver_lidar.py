import serial
import struct
import math

class LidarLD19:
    def __init__(self, port='/dev/ttyUSB0', baudrate=230400):
        self.ser = serial.Serial(port, baudrate, timeout=1)
        self.buffer = b""

    def read_data(self):
        """
        Lê e decodifica os pacotes do LiDAR.
        Retorna uma lista de tuplas: (ângulo_graus, distância_mm)
        """
        pontos_detectados = []
        
        try:
            # Lê chunks de dados da porta serial
            data = self.ser.read(self.ser.in_waiting or 1)
            self.buffer += data

            # O pacote tem 47 bytes e começa com 0x54 0x2C
            while len(self.buffer) >= 47:
                # Procura o cabeçalho
                index = self.buffer.find(b'\x54\x2c')
                
                # Se não achar ou se o buffer estiver desalinhado
                if index == -1:
                    self.buffer = self.buffer[-1:] # Mantém o último byte por segurança
                    continue
                
                # Se achou o cabeçalho mas ele não está no começo, descarta o lixo anterior
                if index > 0:
                    self.buffer = self.buffer[index:]
                    continue
                
                # Verifica se temos o pacote completo (47 bytes)
                if len(self.buffer) < 47:
                    break

                # Extrai o pacote bruto
                packet = self.buffer[:47]
                self.buffer = self.buffer[47:] # Remove do buffer

                # --- DECODIFICAÇÃO DO PROTOCOLO LD19 ---
                # Byte 0: 0x54 (Header)
                # Byte 1: 0x2C (VerLen)
                # Byte 2-3: Velocidade (Graus por segundo)
                # Byte 4-5: Ângulo Inicial
                # Byte 42-43: Ângulo Final
                
                # Desempacota dados básicos (Little Endian <)
                # H = unsigned short (2 bytes)
                speed, start_angle, end_angle = struct.unpack('<HH36xH2x', packet[2:46]) # Pula os dados do meio por enquanto
                
                start_angle = start_angle / 100.0
                end_angle = end_angle / 100.0
                
                # Correção de virada de 360 (se começar em 350 e terminar em 10, por exemplo)
                if end_angle < start_angle:
                    end_angle += 360

                # Passo angular entre cada um dos 12 pontos do pacote
                step_angle = (end_angle - start_angle) / 11 if 11 > 0 else 0

                # Processa os 12 pontos de medição (bytes 6 a 41)
                # Cada ponto são 3 bytes: 2 de distância + 1 de intensidade
                data_points = packet[6:42]
                
                for i in range(12):
                    # Pega os 3 bytes do ponto atual
                    block = data_points[i*3 : (i+1)*3]
                    
                    # Distância são os 2 primeiros bytes
                    distance = block[0] | (block[1] << 8)
                    
                    # Intensidade é o 3º byte (não vamos usar agora)
                    # confidence = block[2]

                    if distance > 0: # Ignora erros de leitura (0)
                        angle = start_angle + step_angle * i
                        if angle >= 360:
                            angle -= 360
                        
                        pontos_detectados.append((angle, distance))

        except Exception as e:
            print(f"Erro no driver: {e}")

        return pontos_detectados

# --- ÁREA DE TESTE ---
if __name__ == "__main__":
    lidar = LidarLD19()
    print("Iniciando leitura do LiDAR... (CTRL+C para parar)")
    
    try:
        while True:
            pontos = lidar.read_data()
            for angle, dist in pontos:
                # Vamos imprimir apenas ângulos "redondos" para não poluir o terminal
                # Ex: Se passar algo perto de 0 graus (frente), 90 (direita), 180 (trás), 270 (esquerda)
                if (0 <= angle < 1) or (89.5 < angle < 90.5) or (179.5 < angle < 180.5) or (269.5 < angle < 270.5):
                     print(f"Ângulo: {angle:.1f}° | Distância: {dist} mm")
                     
    except KeyboardInterrupt:
        print("\nParando...")
        lidar.ser.close()
