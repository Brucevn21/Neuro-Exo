# NeuroExo_Firmware fork (BeagleBone EEG app + phone server)

Fork of the other team's repo [liannesr/NeuroExo_Firmware](https://github.com/liannesr/NeuroExo_Firmware)
at commit `bc20c32` (2026-04-28): the Brain-eNet EEG app (`./main`, C++) and the phone BLE server
(`neuroexo_server.py`) that run on the BeagleBone Black as `~/Brain-eNet_v4`.

The first commit adding this folder is that upstream snapshot unchanged (minus compiled binaries,
object files and the FIR test audio). Every later commit touching this folder is our change, so
`git log -p -- NeuroExo_Firmware_Fork` shows exactly what we did to their code.

The local clone `../NeuroExo_Firmware/` (untracked) is the upstream repo itself; keep it for pulling
their updates and merge them in here by hand.
