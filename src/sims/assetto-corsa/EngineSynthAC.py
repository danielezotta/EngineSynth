"""Stock Assetto Corsa app for the live engine synth."""
import os
import subprocess

import ac


APP_NAME = "Engine Synth"
# Car folder in lower case -> preset. Keep the cars in sync with csp/EngineSynthBridge.lua (InstallTest compares them).
# build.ps1 and release.ps1 read the presets from here.
CARS = {
    "actk_lancia_stratos_gr4": "lancia_stratos_hf.ini",
    "ford_escort_wrc_by_jlr": "ford_escort_rs_cosworth_grpa.ini",  # the same Cosworth YB engine
    "grb_lancia_037": "lancia_037.ini",
    "ks_abarth_595ss": "fiat_abarth_595_ss.ini",
    "ks_abarth_595ss_s1": "fiat_abarth_595_ss.ini",
    "ks_abarth_595ss_s2": "fiat_abarth_595_ss.ini",  # the game tunes it to 65 bhp, the sound stays the 32 hp engine's
    "ks_audi_r8_plus": "audi_r8_v10_plus.ini",
    "lf_skoda_fabia_rs_rally2": "skoda_fabia_rs_rally2.ini",
    "toyota_yaris_gr_rally 2": "toyota_gr_yaris_rally2.ini",
}
APP_DIR = os.path.dirname(os.path.abspath(__file__))
BACKEND = os.path.join(APP_DIR, "EngineSynthAC.exe")
CREATE_NO_WINDOW = 0x08000000

process = None
outside = False
status_label = None
start_button = None
mix_button = None


def set_status(text):
    ac.setText(status_label, text)


def stop_backend():
    global process
    if process is not None and process.poll() is None:
        try:
            process.terminate()
        except OSError:
            if process.poll() is None:
                raise
    process = None


def toggle_synth(*args):
    if process is not None and process.poll() is None:
        try:
            stop_backend()
        except OSError as error:
            ac.log("Engine Synth: could not stop backend: " + str(error))
            set_status("Could not stop the synth.")
            return
        ac.setText(start_button, "Start synth")
        set_status("Stopped")
        return
    start_synth()


def start_synth():
    global process
    car = ac.getCarName(0)
    preset = CARS.get(car.lower())
    if preset is None:
        set_status("No synth for this car.")
        return
    preset = os.path.join(APP_DIR, "presets", preset)
    if not os.path.isfile(BACKEND) or not os.path.isfile(preset):
        set_status("Synth files missing. Reinstall the app.")
        return

    command = [BACKEND, preset, "--parent", str(os.getpid()), "--car", car, "--csp", "--app-mix"]
    if outside:
        command.append("--out")
    try:
        process = subprocess.Popen(command, cwd=APP_DIR, creationflags=CREATE_NO_WINDOW)
    except OSError as error:
        ac.log("Engine Synth: could not launch backend: " + str(error))
        set_status("Could not start the synth.")
        return
    ac.setText(start_button, "Stop synth")
    set_status("Synth running. Drive to hear it.")


def toggle_mix(*args):
    global outside
    if process is not None and process.poll() is None:
        set_status("Stop the synth to change the fallback.")
        return
    outside = not outside
    ac.setText(mix_button, "Fallback: Exterior" if outside else "Fallback: Cockpit")
    set_status("Ready")


def acMain(ac_version):
    global status_label, start_button, mix_button
    window = ac.newApp(APP_NAME)
    ac.setSize(window, 280, 110)
    status_label = ac.addLabel(window, "")
    ac.setPosition(status_label, 12, 39)

    start_button = ac.addButton(window, "Start synth")
    ac.setPosition(start_button, 12, 68)
    ac.setSize(start_button, 120, 27)
    ac.addOnClickedListener(start_button, toggle_synth)

    mix_button = ac.addButton(window, "Fallback: Cockpit")
    ac.setPosition(mix_button, 142, 68)
    ac.setSize(mix_button, 126, 27)
    ac.addOnClickedListener(mix_button, toggle_mix)

    start_synth()
    return APP_NAME


def acUpdate(delta_t):
    global process
    if process is None:
        return
    code = process.poll()
    if code is not None:
        process = None
        ac.setText(start_button, "Start synth")
        set_status("Synth exited (code {}).".format(code))


def acShutdown():
    try:
        stop_backend()
    except OSError as error:
        ac.log("Engine Synth: could not stop backend: " + str(error))
