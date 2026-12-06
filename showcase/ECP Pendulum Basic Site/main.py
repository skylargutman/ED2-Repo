import json
import os
from threading import Thread

import serial
from flask import Flask, render_template, request, Response

app = Flask(__name__)
ser = serial.Serial(os.environ.get("DEVICE", "/dev/ttyUSB0"), baudrate=int(os.environ.get("BAUD", "115200")))

control_effort = []
rod_pos = []
body_pos = []


@app.route("/")
def home():
    data = {
        "rod": rod_pos,
        "body": body_pos,
    }
    return render_template("main.jinja2", data=data)


blankResponse = Response("", 200, headers={"HX-Reswap": "none"})


def sendSerial(line):
    print(f"> {line}")
    ser.write(f"{line}\n".encode('utf-8'))


@app.route("/ctrl/start", methods=["POST"])
def ctrl_start():
    sendSerial("balance")
    return blankResponse


@app.route("/ctrl/stop", methods=["POST"])
def ctrl_stop():
    sendSerial("stop")
    return blankResponse


@app.route("/ctrl/reset", methods=["POST"])
def ctrl_reset():
    sendSerial("reset")
    return blankResponse


@app.route("/ctrl/rod", methods=["POST"])
def ctrl_rod():
    val = list(request.form.keys())[0]
    print(val)
    sendSerial(f"rod {val}")
    return blankResponse


@app.route("/ctrl/body", methods=["POST"])
def ctrl_body():
    val = list(request.form.keys())[0]
    print(val)
    sendSerial(f"body {val}")
    return blankResponse


def Main():
    debug = os.environ.get("DEBUG", "true") == "true"
    print("Starting...")
    Thread(target=serial_loop).start()
    print("Starting Flask")
    if debug:
        app.config['TEMPLATES_AUTO_RELOAD'] = True
    app.run()


def serial_loop():
    while True:
        data = {}
        try:
            line = ser.readline().decode('utf-8').strip()
            print(line)
            data = json.loads(line)
        except Exception as ex:
            print(ex)

        if data.get("type") == "telemetry":
            control_effort.append(data["control"])
            rod_pos.append(data["rod_pos"])
            body_pos.append(data["body_pos"])

            for q in [control_effort, rod_pos, body_pos]:
                while len(q) > 100:
                    q.pop(0)


if __name__ == "__main__":
    Main()
