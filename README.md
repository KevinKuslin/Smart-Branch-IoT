## Running the Local MQTT Broker

### Prerequisites
- Windows 10/11
- Eclipse Mosquitto installed
- PowerShell

### Start the broker

1. Clone this repository.
2. Install Eclipse Mosquitto from https://mosquitto.org/download/.
3. Open PowerShell in the project root.
4. Create the broker data directory:

   ```powershell
   New-Item -ItemType Directory -Force -Path ".\mosquitto\data"
   ```

5. Start Mosquitto:

   ```powershell
   & "C:\Program Files\mosquitto\mosquitto.exe" -c ".\mosquitto\mosquitto.conf" -v
   ```

The local MQTT broker listens on port `1883`.

### Test the broker

Open another PowerShell terminal and subscribe:

```powershell
& "C:\Program Files\mosquitto\mosquitto_sub.exe" -h localhost -p 1883 -t "smartbranch/#" -v
```

Keep this terminal open to monitor incoming MQTT messages.
