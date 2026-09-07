import websocket
import json

def on_message(ws, message):
    print("Received:", message[:200])

def on_error(ws, error):
    print("Error:", error)

def on_close(ws, close_status_code, close_msg):
    print("Closed")

def on_open(ws):
    print("Opened")
    ws.send(json.dumps({
        "op": "subscribe",
        "topic": "/scan_raw",
        "type": "sensor_msgs/LaserScan"
    }))

ws = websocket.WebSocketApp("ws://192.168.149.1:9090",
                            on_message=on_message,
                            on_error=on_error,
                            on_close=on_close,
                            on_open=on_open)
ws.run_forever()
