from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Request
from fastapi.responses import HTMLResponse
from fastapi.templating import Jinja2Templates
from pydantic import BaseModel
import json

from database import engine, SessionLocal
from models import Base, Produccion, Temperatura, Velocidad

# ===================================
# CREAR TABLAS
# ===================================
Base.metadata.create_all(bind=engine)

app = FastAPI()
templates = Jinja2Templates(directory="templates")

# Memoria RAM rápida para los botones del menú principal
estado_actual = {
    "temperatura": 0.0, "rpm_objetivo": 0, "rpm_real": 0, 
    "estado_motor": "---", "lote": "---", "packs": 0
}

# ===================================
# RUTA PRINCIPAL (LA INTERFAZ WEB)
# ===================================
@app.get("/", response_class=HTMLResponse)
@app.get("/dashboard", response_class=HTMLResponse)
def dashboard(request: Request):
    # Especificamos explícitamente "request=" y "name="
    return templates.TemplateResponse(request=request, name="dashboard.html")

@app.get("/api/estado_actual")
def api_estado_actual():
    return estado_actual

# ===================================
# TÚNEL WEBSOCKET PARA EL ESP32
# ===================================
@app.websocket("/ws_maquina")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    print("[+] ESP32 Conectado para enviar datos rápidos")
    
    db = SessionLocal()
    ultimo_conteo_total = -1 

    try:
        while True:
            data_str = await websocket.receive_text()
            datos = json.loads(data_str)

            # 1. Actualizar memoria de los botones
            temp = datos.get("temperatura")
            estado_actual["temperatura"] = temp if temp is not None else 0.0
            
            estado_actual["rpm_objetivo"] = datos.get("rpm_objetivo", 0)
            estado_actual["rpm_real"] = datos.get("rpm_real", 0)
            estado_actual["estado_motor"] = datos.get("estado", "NORMAL")
            estado_actual["lote"] = datos.get("lote", "---")
            
            packs_recibidos = datos.get("packs", 0)
            if packs_recibidos > 0:
                estado_actual["packs"] = packs_recibidos

            # 2. Guardar Temperatura (Historial) - Solo si no es nula
            if temp is not None:
                db.add(Temperatura(temperatura=temp))

            # 3. Guardar Velocidad (Historial)
            if "rpm_real" in datos:
                rpm_obj = datos.get("rpm_objetivo", 0)
                rpm_real = datos.get("rpm_real", 0)
                eficiencia = (rpm_real / rpm_obj * 100) if rpm_obj > 0 else 0
                db.add(Velocidad(
                    rpm_objetivo=rpm_obj,
                    rpm_real=rpm_real,
                    eficiencia=eficiencia,
                    estado=datos.get("estado", "NORMAL")
                ))

            # 4. Guardar Producción (Solo si detecta un pack NUEVO)
            if packs_recibidos != ultimo_conteo_total and packs_recibidos > 0:
                db.add(Produccion(lote=datos.get("lote", "---"), packs=packs_recibidos))
                ultimo_conteo_total = packs_recibidos

            db.commit()

    except WebSocketDisconnect:
        print("[-] ESP32 Desconectado")
    except Exception as e:
        print(f"[!] Error: {e}")
    finally:
        db.close()

# ===================================
# RUTAS JSON PARA GRÁFICAS Y TABLAS
# ===================================
@app.get("/datos_temperatura")
def datos_temperatura():
    db = SessionLocal()
    try:
        # Obtenemos los últimos 30 registros para la gráfica
        registros = db.query(Temperatura).order_by(Temperatura.id.desc()).limit(30).all()
        # Los invertimos para que el más viejo esté a la izquierda en la gráfica
        registros.reverse()
        return [{"temperatura": r.temperatura, "fecha": r.fecha.strftime("%H:%M:%S")} for r in registros]
    finally:
        db.close()

@app.get("/datos_velocidad")
def datos_velocidad():
    db = SessionLocal()
    try:
        registros = db.query(Velocidad).order_by(Velocidad.id.desc()).limit(30).all()
        registros.reverse()
        return [
            {"rpm_objetivo": r.rpm_objetivo, "rpm_real": r.rpm_real, 
             "eficiencia": round(r.eficiencia, 1), "estado": r.estado, 
             "fecha": r.fecha.strftime("%H:%M:%S")} for r in registros
        ]
    finally:
        db.close()

@app.get("/datos_produccion")
def datos_produccion():
    db = SessionLocal()
    try:
        registros = db.query(Produccion).order_by(Produccion.id.desc()).all()
        return [{"lote": r.lote, "packs": r.packs, "fecha": r.fecha.strftime("%H:%M:%S")} for r in registros]
    finally:
        db.close()