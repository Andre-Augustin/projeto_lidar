import serial
import time

# Configurações do D200 (geralmente LD19/LD06)
PORTA = '/dev/ttyUSB0'
BAUDRATE = 230400  # Velocidade padrão desses sensores modernos

try:
    print(f"Tentando abrir {PORTA} a {BAUDRATE} baud...")
    ser = serial.Serial(PORTA, BAUDRATE, timeout=1)
    
    if ser.is_open:
        print("Porta aberta com sucesso! Lendo dados...")
        
        # Tenta ler 50 vezes
        for i in range(50):
            # Lê o que estiver no buffer
            if ser.in_waiting > 0:
                dados = ser.read(ser.in_waiting)
                # Mostra os bytes em formato HEX para a gente ver se faz sentido
                print(f"Leitura {i}: {dados.hex().upper()}")
            else:
                print(f"Leitura {i}: ... (silêncio na linha)")
            
            time.sleep(0.1)
            
    ser.close()
    print("\nTeste finalizado.")

except serial.SerialException as e:
    print(f"ERRO DE PERMISSÃO OU CONEXÃO: {e}")
    print("Dica: Você rodou o comando 'newgrp dialout' ou reiniciou o PC?")
except Exception as e:
    print(f"Erro genérico: {e}")
