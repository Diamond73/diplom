#!/bin/bash

# Останавливаем и удаляем старый контейнер если существует
docker stop diplom 2>/dev/null
docker rm diplom 2>/dev/null

# Настраиваем доступ к X11 серверу для root
xhost +SI:localuser:root

# Запускаем контейнер в ИНТЕРАКТИВНОМ режиме
docker run -it \
    --env="DISPLAY" \
    --env="QT_X11_NO_MITSHM=1" \
    --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
    --name diplom \
    tech:1.0