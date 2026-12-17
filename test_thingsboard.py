import json
import os
import paho.mqtt.client as mqtt

BROKER = "localhost"
PORT = 1883
TOPIC = "v1/devices/me/telemetry"
TOKEN = os.environ["TB_TOKEN"]   # device access token, never hard-coded

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.username_pw_set(TOKEN)
client.connect(BROKER, PORT)
client.loop_start()

message = {"range_m": 1500, "closing_speed_mps": 19.8, "cpa_m": 147.7, "alarm": False}
info = client.publish(TOPIC, json.dumps(message), qos=1)
info.wait_for_publish()
print("Published:", message)

client.loop_stop()
client.disconnect()
