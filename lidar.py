import serial
import math
import numpy as np
import open3d as o3d
import threading
import time

# --- CONFIGURAÇÃO ---
SERIAL_PORT = 'COM4'
BAUD_RATE = 115200

# Dicionário para guardar apenas a última leitura de cada ângulo (limpa o rastro)
leituras_atuais = {} 
rodando = True

def ler_lidar():
    global rodando, leituras_atuais
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
        while rodando:
            if ser.in_waiting > 0:
                linha = ser.readline().decode('utf-8', errors='ignore').strip()
                if "Angulo:" in linha and "Distancia:" in linha:
                    try:
                        partes = linha.replace("Angulo:", "").replace("Distancia:", "").split()
                        ang = round(float(partes[0])) # Arredonda para agrupar por grau
                        dist = float(partes[1])
                        
                        # FILTRO DINÂMICO: Só armazena se detectar algo entre 15cm e 8m
                        if 150 < dist < 8000:
                            rad = math.radians(ang)
                            x = dist * math.cos(rad)
                            y = dist * math.sin(rad)
                            # Guarda apenas a leitura mais recente deste ângulo
                            leituras_atuais[ang] = [x, y, 0]
                        else:
                            # Se a distância for infinita ou erro, remove o ponto do mapa
                            leituras_atuais.pop(ang, None)
                    except: continue
    except: rodando = False

def visualizar():
    global rodando, leituras_atuais
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="LIDAR - Detecção em Tempo Real", width=1280, height=720)
    
    opt = vis.get_render_option()
    opt.background_color = np.asarray([1, 1, 1]) # Fundo Branco
    opt.point_size = 4.0 # Pontos maiores para ver com clareza
    
    # Eixos de referência aumentados para facilitar o zoom out
    eixos = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1000.0)
    vis.add_geometry(eixos)
    
    pcd = o3d.geometry.PointCloud()
    geometria_add = False

    while rodando:
        if len(leituras_atuais) > 0:
            # Converte o dicionário de ângulos em uma lista de pontos
            pontos = list(leituras_atuais.values())
            nuvem_pontos = np.array(pontos)
            
            pcd.points = o3d.utility.Vector3dVector(nuvem_pontos)
            pcd.paint_uniform_color([0, 0, 0]) # Pontos Pretos
            
            if not geometria_add:
                vis.add_geometry(pcd)
                geometria_add = True
                # Força um zoom out inicial maior
                ctr = vis.get_view_control()
                ctr.set_zoom(0.1) 
            
            vis.update_geometry(pcd)
            
        vis.poll_events()
        vis.update_renderer()
        time.sleep(0.02)
        if not vis.poll_events(): break

    rodando = False
    vis.destroy_window()

if __name__ == "__main__":
    threading.Thread(target=ler_lidar, daemon=True).start()
    visualizar()
