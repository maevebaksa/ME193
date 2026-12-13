# Pi Wi-Fi and Steam Deck direct control

Use Raspberry Pi OS with NetworkManager managing wlan0, an AP-capable radio, a configured Wi-Fi country and Wi-Fi enabled. Keep Baksa Fi Robot enabled for automatic connection in NetworkManager. It can be completely offline.

## Before leaving router range

1. Install the updated Deck controller and run **System → Update Pi** from that version, or use the updated Pi installer. Software installation needs access to GitHub and package sources. A Pi already running the robot can install just this service from the updated checkout with `sudo bash scripts/install-wifi.sh`. It needs dnsmasq-base for DHCP.
2. While paired over SSH, open **System → Pi Wi-Fi → Show hotspot details**. Save the password in the Deck Wi-Fi settings when joining. The Deck controller remembers the unique hotspot name. The password stays on the Pi unless you save it in Wi-Fi settings. From a local Pi terminal, `sudo cat /var/lib/me193-wifi/hotspot` also shows the credentials.
3. Reboot with the router off to test. Every boot gives saved autoconnect profiles 25 seconds from service start. If wlan0 stays disconnected, the Pi starts a protected 2.4 GHz ME193-xxxxxx hotspot. Activation can take a few additional seconds. A later Wi-Fi loss starts the same timer. Local connection state alone counts, regardless of internet access.

## Direct control

Join the hotspot in SteamOS and stay connected when warned about internet access. The native app checks the active SSID every three seconds. It uses 10.42.0.1 temporarily with your normal robot port and token. Only a recognized hotspot triggers automatic connection. Verify an unfamiliar hotspot before pressing Connect. On other devices, use the same address and the usual paired controller credentials.

While the Deck is between networks, the controller leaves the current settings alone. When the router returns, choose **System → Pi Wi-Fi → Retry saved Wi-Fi** on the hotspot or reboot the Pi. An idle hotspot automatically retries saved networks every 60 seconds. If any Wi-Fi station is associated, or the Pi cannot reliably query station status using `iw`, it keeps the hotspot active to avoid interrupting control. Retrying briefly shuts down the hotspot because wlan0 is a single radio; if no saved network connects within 25 seconds, the hotspot returns. Disconnect clients to allow automatic retries, or use the explicit Retry saved Wi-Fi action to switch immediately. Rejoin the router on the Deck. The app restores the previous endpoint and retries for about 30 seconds. Use Connect if the robot is still starting.

To change networks, disarm and enter the router SSID and WPA2 Personal passphrase in **Pi Wi-Fi**, then press **Switch Wi-Fi**. SSH uses the Pi login and requires sudo access. A queued request drops the link after a short delay. Join the new network on the Deck. If the Pi gets a different address, use its hostname ending in .local or the new IP. A failed attempt brings the hotspot back. Existing profiles are retained.

For troubleshooting, run `systemctl status me193-wifi` and `journalctl -u me193-wifi -b` on the Pi. To disable automatic fallback, use `sudo systemctl disable --now me193-wifi`. The hotspot profile itself has autoconnect disabled.
