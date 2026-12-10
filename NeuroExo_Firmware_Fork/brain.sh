######################################################################################################################
# PURPOSE: To provide a class that will allow the transfer and set up of amplifier device used for Brain-eNet project.
#          Added auto BLE advertising at boot.
# BY: Lianne Sánchez-Rodríguez
# INSTITUTION: University of Houston
#######################################################################################################################

#! /bin/bash

# ========================
# 1 — Auto BLE Advertising
# ========================

# Enable Bluetooth
sleep 20
sudo bluetoothctl <<EOF
power on
discoverable on
pairable on
agent on
system-alias beagleboneBLE
advertise on
quit
EOF

echo "✅ Bluetooth advertising enabled"

# ========================
# 2 — Wi-Fi Setup (Optional)
# ========================
# Commands for connection to public UH Guest wi-fi if you need to connect to a private wifi perform commands on terminal
# and you will need to enter password
# sudo connmanctl
# connmanctl enable wifi
# connmanctl scan wifi
# connmanctl services
# connmanctl tether wifi off
# connmanctl services
# connmanctl config wifi_508cb13e59a5_596f757368616c6c6e6f7470617373_managed_psk 
# connmanctl agent on
# connmanctl connect wifi_508cb13e59a5_596f757368616c6c6e6f7470617373_managed_psk 
# connmanctl services
# connmanctl quit

# ========================
# 3 — Install Libraries
# ========================

# Install libsoc
git clone https://github.com/jackmitch/libsoc.git libsoc
cd libsoc
autoreconf -i
sudo ./configure --with-board-configs
sudo make
sudo make install
sudo ldconfig
cd ..
echo "✅ Completed Installation of libsoc!"

# Install spi-tools
git clone https://github.com/cpb-/spi-tools.git spi-tools
cd spi-tools
autoreconf -fim
sudo ./configure
sudo make
sudo make install
echo "✅ Completed installation of spi-tools!"

# Install Eigen library
sudo apt-get install -y libeigen3-dev

# ========================
# 4 — Reboot
# ========================
sudo reboot
