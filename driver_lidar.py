import serial
import struct
import time

class LidarLD19:
    def __init__(self, port='/dev/ttyUSB0', baudrate=230400):
        self.ser = serial.Serial(port, baudrate, timeout=1)
        self.buffer = b""
        
    def ler_pacotes(self):
        """ Gera pontos individuais (para uso interno) """
        data = self.ser.read(self.ser.in_waiting or 1)
        self.buffer += data

        while len(self.buffer) >= 47:
            index = self.buffer.find(b'\x54\x2c')
            if index == -1:
                self.buffer = self.buffer[-1:]
                continue
            if index > 0:
                self.buffer = self.buffer[index:]
                continue
            if len(self.buffer) < 47:
                break

            packet = self.buffer[:47]
            self.buffer = self.buffer[47:]

            try:
                speed, start_angle, end_angle = struct.unpack('<HH36xH2x', packet[2:46])
                start_angle /= 100.0
                end_angle /= 100.0
                
                if end_angle < start_angle: end_angle += 360

                step = (end_angle - start_angle) / 11 if 11 > 0 else 0
                data_points = packet[6:42]
                
                pontos_pacote = []
                for i in range(12):
                    block = data_points[i*3 : (i+1)*3]
                    distance = block[0] | (block[1] << 8)
                    if distance > 0:
                        angle = start_angle + step * i
                        if angle >= 360: angle -= 360
                        pontos_pacote.append((angle, distance))
                yield pontos_pacote
            except Exception:
                pass

    def get_360_scan(self):
        """ Lê dados até completar uma volta de 360 graus para o SLAM """
        scan_array = [0] * 360
        last_angle = 0
        timeout = time.time() + 1.0
        
        while time.time() < timeout:
            for pontos in self.ler_pacotes():
                for angle, dist in pontos:
                    angle_int = int(angle) % 360
                    scan_array[angle_int] = dist
                    
                    # Se passou do final da volta (ex: de 350º para 5º)
                    if last_angle > 300 and angle < 50:
                        return scan_array
                    last_angle = angle
        return scan_array

    def close(self):
        self.ser.close()
