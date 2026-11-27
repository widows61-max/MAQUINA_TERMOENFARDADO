from sqlalchemy import Column
from sqlalchemy import Integer
from sqlalchemy import Float
from sqlalchemy import String
from sqlalchemy import DateTime

from datetime import datetime

from database import Base

# =========================
# TABLA PRODUCCION
# =========================
class Produccion(Base):

    __tablename__ = "produccion"

    id = Column(
        Integer,
        primary_key=True,
        index=True
    )

    lote = Column(String)

    packs = Column(Integer)

    fecha = Column(
        DateTime,
        default=datetime.now
    )

# =========================
# TABLA TEMPERATURA
# =========================
class Temperatura(Base):

    __tablename__ = "temperatura"

    id = Column(
        Integer,
        primary_key=True,
        index=True
    )

    temperatura = Column(Float)

    fecha = Column(
        DateTime,
        default=datetime.now
    )

# =========================
# TABLA VELOCIDAD
# =========================
class Velocidad(Base):

    __tablename__ = "velocidad"

    id = Column(
        Integer,
        primary_key=True,
        index=True
    )

    rpm_objetivo = Column(Float)

    rpm_real = Column(Float)

    eficiencia = Column(Float)

    estado = Column(String)

    fecha = Column(
        DateTime,
        default=datetime.now
    )