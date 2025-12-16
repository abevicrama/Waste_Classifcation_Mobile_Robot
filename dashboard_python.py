from nicegui import ui
import socketio
import asyncio

# --- CONFIGURATION ---
ROBOT_URL = 'https://localhost:5000'

# --- SOCKET IO CLIENT ---
sio = socketio.AsyncClient(ssl_verify=False)

# --- STATE VARIABLES ---
raw_src = "https://via.placeholder.com/320x240?text=Waiting+Raw"
det_src = "https://via.placeholder.com/320x240?text=Waiting+Detection"
hsv_src = "https://via.placeholder.com/320x240?text=Waiting+HSV"

# --- UI DEFINITION ---
@ui.page('/')
def index():
    ui.colors(primary='#333', secondary='#555', accent='#00ffff')
    
    with ui.column().classes('w-full items-center bg-gray-900 min-h-screen p-4 text-white'):
        
        # Header
        with ui.row().classes('w-full max-w-6xl justify-between items-center mb-4'):
            ui.label('Robot Dashboard (NiceGUI)').classes('text-3xl font-bold')
            with ui.column().classes('items-end'):
                status_label = ui.label('Connecting...').classes('text-orange-500 font-bold')
                time_label = ui.label('00:00:00')

        # Connect Logic
        async def connect_socket():
            try:
                if not sio.connected:
                    await sio.connect(ROBOT_URL, transports=['websocket', 'polling'])
                    status_label.text = 'Connected'
                    status_label.classes(replace='text-green-500')
            except Exception as e:
                status_label.text = f'Error: {str(e)}'
                status_label.classes(replace='text-red-500')
                # Suggest Cert Fix
                ui.notify(f"SSL Error? Visit {ROBOT_URL} to accept cert!", type='warning', close_button=True, timeout=0)

        ui.timer(2.0, connect_socket) # Check connection loop

        # Video Section
        with ui.row().classes('w-full max-w-6xl justify-between gap-4'):
            
            # Card 1: Raw
            with ui.card().classes('w-1/3 bg-black border-2 border-gray-700 p-0 relative'):
                ui.label('Raw Camera').classes('absolute top-2 left-2 bg-black/50 px-2 rounded z-10 text-xs')
                img_raw = ui.image(raw_src).classes('w-full object-contain').style('aspect-ratio: 4/3')
            
            # Card 2: Detection
            with ui.card().classes('w-1/3 bg-black border-2 border-gray-700 p-0 relative'):
                ui.label('Waste Detection').classes('absolute top-2 left-2 bg-black/50 px-2 rounded z-10 text-xs')
                img_det = ui.image(det_src).classes('w-full object-contain').style('aspect-ratio: 4/3')

            # Card 3: HSV
            with ui.card().classes('w-1/3 bg-black border-2 border-gray-700 p-0 relative'):
                ui.label('Path/HSV').classes('absolute top-2 left-2 bg-black/50 px-2 rounded z-10 text-xs')
                img_hsv = ui.image(hsv_src).classes('w-full object-contain').style('aspect-ratio: 4/3')

        # Data Section
        with ui.row().classes('w-full max-w-6xl justify-center gap-8 mt-8 text-xl'):
            with ui.row().classes('items-center gap-2'):
                ui.label('Waste Detected:')
                lbl_waste = ui.label('NO').classes('font-bold')
            
            with ui.row().classes('items-center gap-2'):
                ui.label('Bin Count:')
                lbl_bins = ui.label('0').classes('font-bold text-blue-400')
                
            with ui.row().classes('items-center gap-2'):
                ui.label('Bin Detected:')
                lbl_bin_det = ui.label('NO').classes('font-bold')

        # --- EVENT HANDLERS ---
        
        @sio.on('video_feed')
        def on_video(data):
            img_det.set_source(data)

        @sio.on('raw_video_feed')
        def on_raw(data):
            img_raw.set_source(data)
            
        @sio.on('hsv_frame')
        def on_hsv(data):
            img_hsv.set_source(data)

        @sio.on('dashboard_update')
        def on_data(data):
            # data: { waste_detected, bin_count, bin_detected }
            if data.get('waste_detected'):
                lbl_waste.text = 'YES'
                lbl_waste.classes(replace='text-red-500')
            else:
                lbl_waste.text = 'NO'
                lbl_waste.classes(replace='text-white')
                
            lbl_bins.text = str(data.get('bin_count', 0))
            
            if data.get('bin_detected'):
                lbl_bin_det.text = 'YES'
                lbl_bin_det.classes(replace='text-green-500')
            else:
                lbl_bin_det.text = 'NO'
                lbl_bin_det.classes(replace='text-white')

        @sio.event
        def disconnect():
            status_label.text = 'Disconnected'
            status_label.classes(replace='text-red-500')

ui.run(port=5001, title='Robot Dashboard', dark=True, show=False, reload=False)
