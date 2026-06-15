import http.server
import ssl
import subprocess
import os
import socket

def get_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('10.255.255.255', 1))
        IP = s.getsockname()[0]
    except Exception:
        IP = '127.0.0.1'
    finally:
        s.close()
    return IP

def main():
    ip = get_ip()
    port = 8765
    cert_file = '.server.pem'
    
    # Generate self-signed cert if not exists
    if not os.path.exists(cert_file):
        print("Generating self-signed certificate for secure context (HTTPS)...")
        try:
            subprocess.run([
                'openssl', 'req', '-new', '-x509', '-keyout', cert_file,
                '-out', cert_file, '-days', '365', '-nodes',
                '-subj', f'/CN={ip}'
            ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            print(f"Error generating SSL certificate: {e}")
            print("Falling back to HTTP (Note: Web Bluetooth will require manual browser configuration)")
            run_http_server(ip, port)
            return

    run_https_server(ip, port, cert_file)

def run_https_server(ip, port, cert_file):
    server_address = ('0.0.0.0', port)
    handler = http.server.SimpleHTTPRequestHandler
    
    # Enable CORS just in case
    class CORSRequestHandler(http.server.SimpleHTTPRequestHandler):
        def end_headers(self):
            self.send_header('Access-Control-Allow-Origin', '*')
            super().end_headers()
            
    httpd = http.server.HTTPServer(server_address, CORSRequestHandler)
    
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(cert_file, cert_file)
    httpd.socket = context.wrap_socket(httpd.socket, server_side=True)
    
    print("\n" + "="*60)
    print(" DENTAL IMU TEST SERVER (SECURE HTTPS)")
    print("="*60)
    print(f"1. Make sure your phone is connected to the SAME WiFi network.")
    print(f"2. Open this URL on your phone's browser (Chrome recommended):")
    print(f"   👉 https://{ip}:{port}/test.html")
    print("="*60)
    print("⚠️  SECURITY WARNING IN BROWSER:")
    print("Since this is a self-signed certificate, your browser will say 'Your connection is not private'.")
    print("This is normal for local development. Click 'Advanced' -> 'Proceed to...' to open the app.")
    print("Web Bluetooth will be fully functional!")
    print("Press Ctrl+C to stop the server.\n")
    
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping server.")

def run_http_server(ip, port):
    server_address = ('0.0.0.0', port)
    httpd = http.server.HTTPServer(server_address, http.server.SimpleHTTPRequestHandler)
    print(f"\nServer running at: http://{ip}:{port}/test.html")
    print("Warning: Web Bluetooth requires HTTPS to function on mobile devices.")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping server.")

if __name__ == '__main__':
    main()
