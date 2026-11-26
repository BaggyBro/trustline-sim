let ros;
let host = window.location.hostname || 'localhost';
let rosbridgePort = '9090';
let videoPort = '8080';

// ROS Topics
let odomSub, speedSub, lidarSub, tcriSub, yoloDetectionsSub;

// State timestamps for staleness tracking
let lastOdomTime = 0;
let lastLidarTime = 0;
let lastTcriTime = 0;

function connectToROS() {
    if (ros) {
        ros.close();
    }
    
    let wsUrl = `ws://${host}:${rosbridgePort}`;
    console.log("Connecting to ROS at " + wsUrl);
    
    ros = new ROSLIB.Ros({
        url: wsUrl
    });

    ros.on('connection', function() {
        console.log('Connected to websocket server.');
        document.getElementById('conn-dot').className = 'dot green';
        document.getElementById('conn-text').innerText = 'Connected';
        subscribeToTopics();
        
        // Update video stream url
        document.getElementById('yolo-stream').src = `http://${host}:${videoPort}/stream?topic=/yolo/annotated`;
    });

    ros.on('error', function(error) {
        console.log('Error connecting to websocket server: ', error);
        document.getElementById('conn-dot').className = 'dot red';
        document.getElementById('conn-text').innerText = 'Error';
    });

    ros.on('close', function() {
        console.log('Connection to websocket server closed.');
        document.getElementById('conn-dot').className = 'dot red';
        document.getElementById('conn-text').innerText = 'Disconnected';
        document.getElementById('yolo-stream').src = '';
    });
}

function subscribeToTopics() {
    // 1. Odom
    odomSub = new ROSLIB.Topic({
        ros: ros,
        name: '/odom',
        messageType: 'nav_msgs/Odometry'
    });
    odomSub.subscribe(function(message) {
        lastOdomTime = Date.now();
        let x = message.pose.pose.position.x;
        document.getElementById('odom-val').innerText = x.toFixed(2);
        
        // Progress bar (assuming 5.0m pipe length)
        let progress = Math.min(Math.max((x / 5.0) * 100, 0), 100);
        document.getElementById('odom-bar').style.width = progress + '%';
        
        document.querySelector('.left-panel').classList.remove('stale-overlay');
        document.getElementById('rover-stale-warning').classList.add('hidden');
    });

    // 2. Speed Override (assuming std_msgs/Float64 or Float32)
    speedSub = new ROSLIB.Topic({
        ros: ros,
        name: '/nav/speed_override',
        messageType: 'std_msgs/Float64' // Adjust if it's Float32
    });
    speedSub.subscribe(function(message) {
        let speed = message.data;
        document.getElementById('speed-val').innerText = speed.toFixed(1);
        
        let bar = document.getElementById('speed-bar');
        bar.style.width = Math.min(Math.abs(speed) * 100, 100) + '%';
        
        if (speed >= 0.8) {
            bar.className = 'speed-fill green';
        } else if (speed > 0 && speed < 0.8) {
            bar.className = 'speed-fill yellow';
        } else if (speed === 0) {
            bar.className = 'speed-fill red';
            bar.style.width = '100%'; // Show full red bar for stopped
        } else {
            bar.className = 'speed-fill';
            bar.style.backgroundColor = 'var(--accent-orange)';
        }
    });

    // 3. Lidar Geometry (Assuming a custom msg or Float32? The prompt says "centre-offset", let's use a generic handler if it's JSON/String or standard msg)
    // Looking at VERIFICATION_REPORT, it was data: '{"stamp_sec": ..., "centre_offset_m": ...}' likely a std_msgs/String JSON payload.
    lidarSub = new ROSLIB.Topic({
        ros: ros,
        name: '/lidar_geometry',
        messageType: 'std_msgs/String'
    });
    lidarSub.subscribe(function(message) {
        lastLidarTime = Date.now();
        try {
            let data = JSON.parse(message.data);
            if (data.centre_offset_m !== undefined) {
                document.getElementById('lidar-val').innerText = data.centre_offset_m.toFixed(4);
            }
        } catch (e) {
            // fallback if it's a raw float message
            document.getElementById('lidar-val').innerText = parseFloat(message.data).toFixed(4);
        }
    });

    // 4. TCRI Segment Report
    tcriSub = new ROSLIB.Topic({
        ros: ros,
        name: '/tcri/segment_report',
        messageType: 'pipeline_msgs/TCRISegmentReport'
    });
    tcriSub.subscribe(function(message) {
        lastTcriTime = Date.now();
        
        // Optimal Action
        let action = message.optimal_action || "UNKNOWN";
        let actionBadge = document.getElementById('action-badge');
        actionBadge.innerText = action;
        
        if (action === "CONTINUE") actionBadge.className = 'badge action-continue';
        else if (action === "SLOW") actionBadge.className = 'badge action-slow';
        else if (action === "STOP_RESCAN") actionBadge.className = 'badge action-stop';
        else if (action === "RETREAT") actionBadge.className = 'badge action-retreat';
        else actionBadge.className = 'badge';

        // Escalation Level
        let esc = message.escalation_level || "UNKNOWN";
        let escBadge = document.getElementById('escalation-badge');
        escBadge.innerText = esc;
        if (esc === "STABLE") escBadge.className = 'badge esc-stable';
        else if (esc === "WARNING") escBadge.className = 'badge esc-warning';
        else if (esc === "CRITICAL" || esc === "CATASTROPHIC") escBadge.className = 'badge esc-critical';
        else escBadge.className = 'badge';

        // Failure Prob
        let failProb = (message.failure_probability || 0) * 100;
        document.getElementById('fail-val').innerText = failProb.toFixed(1) + '%';
        document.getElementById('fail-bar').style.width = failProb + '%';

        // Causal Label
        document.getElementById('causal-val').innerText = message.causal_label || "None";

        // Explainability Report
        if (action === "STOP_RESCAN" || action === "RETREAT") {
            let logText = message.explainability_report || "No report generated.";
            document.getElementById('explain-box').innerText = logText;
        }

        // Timeline Append
        let tlContainer = document.getElementById('timeline-container');
        let block = document.createElement('div');
        block.className = `tl-block ${action}`;
        block.title = `Seg ${message.segment_id}: ${action} (x: ${message.segment_start_x.toFixed(1)}-${message.segment_end_x.toFixed(1)})`;
        tlContainer.appendChild(block);

        document.querySelector('.center-panel').classList.remove('stale-overlay');
        document.getElementById('tcri-stale-warning').classList.add('hidden');
    });

    // 5. YOLO Detections (Assuming standard vision_msgs or string array)
    // The prompt just says "recent detections from /yolo/detections"
    yoloDetectionsSub = new ROSLIB.Topic({
        ros: ros,
        name: '/yolo/detections',
        messageType: 'std_msgs/String' // Adjust dynamically if possible, or parse JSON
    });
    yoloDetectionsSub.subscribe(function(message) {
        let ul = document.getElementById('detections-list');
        let li = document.createElement('li');
        li.innerText = message.data; // Just dump the data or parse if JSON
        try {
            let data = JSON.parse(message.data);
            if (Array.isArray(data)) {
                li.innerText = data.map(d => `${d.class} (${d.confidence.toFixed(2)})`).join(', ');
            }
        } catch(e) {}
        
        ul.insertBefore(li, ul.firstChild);
        if (ul.childNodes.length > 20) {
            ul.removeChild(ul.lastChild);
        }
    });
}

// Staleness Checker
setInterval(function() {
    let now = Date.now();
    
    // Check Rover State (odom & lidar) - 3 sec timeout
    if (lastOdomTime > 0 && (now - lastOdomTime > 3000)) {
        document.querySelector('.left-panel').classList.add('stale-overlay');
        document.getElementById('rover-stale-warning').classList.remove('hidden');
    }
    
    // Check TCRI - 5 sec timeout
    if (lastTcriTime > 0 && (now - lastTcriTime > 5000)) {
        document.querySelector('.center-panel').classList.add('stale-overlay');
        document.getElementById('tcri-stale-warning').classList.remove('hidden');
    }
}, 1000);

// Init
window.onload = function() {
    connectToROS();
};
