FROM python:3.11-slim

RUN apt-get update && apt-get install -y \
    python3-opencv \
    libgl1 \
    libglib2.0-0 \
    libsm6 \
    libxrender1 \
    libxext6 \
    libegl1 \
    libgles2 \
    libglx0 \
    git \
    gcc \
    g++ \
    make \
    cmake \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /app

# Копируем зависимости и устанавливаем их
COPY req.txt .
COPY v1.0.py .
COPY v1.1.py .
RUN pip install --upgrade pip
RUN pip install --no-cache-dir -r req.txt
CMD ["bash", "-c", "tail -f /dev/null"]