from flask import Flask, render_template
import os

app = Flask(__name__)

@app.route('/')
def index():
    return render_template('dashboard.html')

if __name__ == '__main__':
    print("Starting Dashboard on port 5001...")
    # Host on all interfaces, port 5001
    app.run(host='0.0.0.0', port=5001, debug=True)
