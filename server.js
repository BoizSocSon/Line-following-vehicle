const dgram = require('dgram');
const fs = require('fs');

const express = require('express');
const http = require('http');
const { Server } = require("socket.io");

const app = express();
const serverHttp = http.createServer(app);
const io = new Server(serverHttp);

app.get('/', (req, res) => {
    res.sendFile(__dirname + '/index.html');
});

const server = dgram.createSocket('udp4');
const PORT = 41234;

const WHEEL_DIAMETER_CM = 6.5;
const ENCODER_HOLES = 20;
const TRACK_WIDTH_CM = 13.0;

const DIST_CALIBRATION = 95.0 / 280.0;
const YAW_CALIBRATION = 1.05;

const CM_PER_TICK = ((Math.PI * WHEEL_DIAMETER_CM) / ENCODER_HOLES) * DIST_CALIBRATION;

let posX = 0.0;
let posY = 0.0;
let theta = 0.0;

let last_T = null;
let last_EL = 0;
let last_ER = 0;

const logFile = 'esp32_map_data.csv';
const logStream = fs.createWriteStream(logFile, { flags: 'a' });

server.on('message', (msg, rinfo) => {
    const dataString = msg.toString().trim();
    const timestamp = new Date().toISOString();

    const parts = dataString.split(',');
    const data = {};
    parts.forEach(part => {
        const [key, value] = part.split(':');
        data[key] = parseFloat(value);
    });

    if (data.T !== undefined && data.EL !== undefined && data.ER !== undefined && data.GZ !== undefined) {
        if (last_T === null) {
            last_T = data.T;
            last_EL = data.EL;
            last_ER = data.ER;
        } else {
            let dt = (data.T - last_T) / 1000.0; 
            if (dt <= 0) dt = 0.001; 

            let delta_EL = data.EL - last_EL; 
            let delta_ER = data.ER - last_ER;

            if (data.SL < 0) delta_EL = -delta_EL;
            if (data.SR < 0) delta_ER = -delta_ER;

            let dist_L = delta_EL * CM_PER_TICK;
            let dist_R = delta_ER * CM_PER_TICK;
            
            let dist_Center = (dist_L + dist_R) / 2.0;

            let gz_rad_s = (data.GZ * Math.PI) / 180.0 * YAW_CALIBRATION;
            theta += gz_rad_s * dt;

            posX += dist_Center * Math.cos(theta);
            posY += dist_Center * Math.sin(theta);

            last_T = data.T;
            last_EL = data.EL;
            last_ER = data.ER;

            console.log(`[MAP] X: ${posX.toFixed(2)} cm | Y: ${posY.toFixed(2)} cm | Yaw: ${(theta * 180/Math.PI).toFixed(2)}°`);
            
            logStream.write(`${timestamp},${dataString},X:${posX.toFixed(2)},Y:${posY.toFixed(2)},THETA:${theta.toFixed(4)}\n`);

            io.emit('map_data', {
                x: posX,
                y: posY,
                theta: theta
            });
        }
    } else {
        console.log(`[UDP Realtime] ${dataString}`);
        logStream.write(`${timestamp},${dataString}\n`);
    }
});

server.on('listening', () => {
    const address = server.address();
    console.log(`UDP Server đang lắng nghe tại: ${address.address}:${address.port}`);
    console.log(`Hãy đảm bảo tắt Firewall (Tường lửa) máy tính nếu không thấy dữ liệu về.`);
});

server.bind(PORT);

io.on('connection', (socket) => {
    socket.on('optimized_map', (data) => {
        socket.broadcast.emit('optimized_map', data);
    });

    socket.on('corrected_pose', (data) => {
        socket.broadcast.emit('corrected_pose', data);
    });
});

serverHttp.listen(3000, () => {
    console.log(`===============================================`);
    console.log(`>>> GIAO DIỆN REAL-TIME MAP ĐANG MỞ TẠI: HTTP://LOCALHOST:3000 <<<`);
    console.log(`===============================================`);
});