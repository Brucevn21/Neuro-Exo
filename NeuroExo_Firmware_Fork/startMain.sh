#!/bin/bash
#/bin/systemctl restart bluetooth
#/bin/hciconfig hci0 reset
python3 /home/debian/Brain-eNet_v4/config_set_up.py
python3 /home/debian/Brain-eNet_v4/neuroexo_server.py
