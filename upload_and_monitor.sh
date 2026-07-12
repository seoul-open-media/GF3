#!/bin/bash
# Upload firmware and automatically restart serial monitor

echo "Uploading firmware..."
~/.platformio/penv/bin/platformio run --target upload

if [ $? -eq 0 ]; then
    echo "Upload successful! Starting monitor in 2 seconds..."
    sleep 2
    ~/.platformio/penv/bin/platformio device monitor --port /dev/ttyACM2
else
    echo "Upload failed!"
    exit 1
fi
