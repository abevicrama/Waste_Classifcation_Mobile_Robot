const video = document.getElementById('videoElement');
const canvas = document.getElementById('canvasElement');
const context = canvas.getContext('2d');
const startBtn = document.getElementById('startBtn');
const stopBtn = document.getElementById('stopBtn');
const cameraSelect = document.getElementById('cameraSelect');
const statusText = document.getElementById('statusText');

let stream = null;
let intervalId = null;
const socket = io();

// Connection status
socket.on('connect', () => {
    statusText.innerText = 'Connected to Server';
    statusText.style.color = '#4CAF50';
});

socket.on('disconnect', () => {
    statusText.innerText = 'Disconnected';
    statusText.style.color = '#f44336';
});

startBtn.addEventListener('click', async () => {
    const facingMode = cameraSelect.value;
    const constraints = {
        video: {
            facingMode: facingMode,
            width: { ideal: 640 },
            height: { ideal: 480 }
        }
    };

    try {
        stream = await navigator.mediaDevices.getUserMedia(constraints);
        video.srcObject = stream;
        
        startBtn.disabled = true;
        stopBtn.disabled = false;
        cameraSelect.disabled = true;

        // Start sending frames
        startStreaming();
    } catch (err) {
        console.error("Error accessing camera: ", err);
        alert("Could not access camera. Please ensure you have granted permissions.");
    }
});

stopBtn.addEventListener('click', () => {
    stopStreaming();
});

function startStreaming() {
    const FPS = 10; // Frames per second
    
    intervalId = setInterval(() => {
        if (!stream) return;

        // Draw video frame to canvas
        canvas.width = video.videoWidth;
        canvas.height = video.videoHeight;
        context.drawImage(video, 0, 0, canvas.width, canvas.height);

        // Convert to base64
        const dataURL = canvas.toDataURL('image/jpeg', 0.5); // 0.5 quality

        // Send to server
        socket.emit('video_frame', dataURL);
    }, 1000 / FPS);
}

function stopStreaming() {
    if (intervalId) {
        clearInterval(intervalId);
        intervalId = null;
    }

    if (stream) {
        stream.getTracks().forEach(track => track.stop());
        stream = null;
    }

    video.srcObject = null;
    startBtn.disabled = false;
    stopBtn.disabled = true;
    cameraSelect.disabled = false;
}
