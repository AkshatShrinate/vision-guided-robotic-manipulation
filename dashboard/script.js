const ros = new ROSLIB.Ros({
    url: "ws://localhost:9090"
});

const connectionStatus = document.getElementById("robotConnection");
const cameraStatus = document.getElementById("cameraStatus");

let rosConnected = false;
let detectedObjects = [];

const commandTopic = new ROSLIB.Topic({
    ros: ros,
    name: "/pick_command",
    messageType: "std_msgs/msg/String"
});

const poseTopic = new ROSLIB.Topic({
    ros: ros,
    name: "/box_world_poses",
    messageType: "std_msgs/msg/String"
});

const jointTopic = new ROSLIB.Topic({
    ros: ros,
    name: "/joint_states",
    messageType: "sensor_msgs/msg/JointState"
});

ros.on("connection", () => {
    rosConnected = true;
    connectionStatus.textContent = "CONNECTED";
    addLog("Connected to ROS 2 through rosbridge.");
});

ros.on("error", (error) => {
    rosConnected = false;
    connectionStatus.textContent = "ERROR";
    addLog("ROS connection error.");
    console.error(error);
});

ros.on("close", () => {
    rosConnected = false;
    connectionStatus.textContent = "DISCONNECTED";
    addLog("ROS connection closed.");
});

poseTopic.subscribe((message) => {
    try {
        detectedObjects = JSON.parse(message.data);
        updateDetectionTable();
    } catch (error) {
        console.error("Could not parse object poses:", error);
    }
});

jointTopic.subscribe((message) => {
    if (message.name && message.name.length > 0) {
        addJointUpdate(message.name.length);
    }
});

function updateDetectionTable() {
    const table = document.getElementById("detectionTable");
    const count = document.getElementById("detectionCount");
    const total = document.getElementById("objectCount");

    if (!table) return;

    count.textContent = detectedObjects.length;
    total.textContent = detectedObjects.length;

    table.innerHTML = "";

    detectedObjects.forEach((object) => {
        const row = document.createElement("tr");

        [object.id, object.color, object.x, object.y, object.z].forEach(value => {
            const cell = document.createElement("td");
            cell.textContent = value === undefined ? "-" :
                typeof value === "number" ? value.toFixed(3) : value;
            row.appendChild(cell);
        });

        table.appendChild(row);
    });

    const manualObject = document.getElementById("manualObject");
    if (manualObject) {
        const currentValue = manualObject.value;
        manualObject.innerHTML = '<option value="">Select object ID</option>';

        detectedObjects.forEach(object => {
            const option = document.createElement("option");
            option.value = object.id;
            option.textContent = `Object ${object.id} (${object.color})`;
            manualObject.appendChild(option);
        });

        if (detectedObjects.some(object => String(object.id) === currentValue)) {
            manualObject.value = currentValue;
        }
    }
}

function addJointUpdate(jointCount) {
    const status = document.getElementById("taskStatus");
    if (status && status.textContent === "Waiting") {
        status.textContent = "Robot data received";
    }
}

const modeTabs = document.querySelectorAll(".mode-tab");

const modeForms = {
    manual: document.getElementById("manualForm"),
    sort: document.getElementById("sortForm"),
    keep: document.getElementById("keepForm")
};

let selectedMode = "manual";

const modeInfo = {
    manual: {
        title: "Manual Pick & Place",
        description: "Select a detected object and specify its destination bin."
    },
    sort: {
        title: "Automatic Color Sorting",
        description: "Automatically sort blue and red objects into selected bins."
    },
    keep: {
        title: "Keep / Remove Objects",
        description: "Choose which color stays on the table and which color is removed."
    }
};

const elements = {
    title: document.getElementById("modeTitle"),
    description: document.getElementById("modeDescription"),
    preview: document.getElementById("commandPreview"),
    execute: document.getElementById("executeButton"),
    currentMode: document.getElementById("currentMode"),
    taskMode: document.getElementById("taskMode"),
    lastCommand: document.getElementById("lastCommand"),
    logs: document.getElementById("activityLogs")
};

function getCommand() {
    if (selectedMode === "manual") {
        const id = document.getElementById("manualObject").value;
        const bin = document.getElementById("manualBin").value;
        return id ? `PICK ${id} DROP ${bin}` : "PICK [ID] DROP [BIN]";
    }

    if (selectedMode === "sort") {
        const blue = document.getElementById("blueBin").value;
        const red = document.getElementById("redBin").value;
        if (blue === red) return "ERROR: Select different bins for each color";
        return `SORT BLUE ${blue} RED ${red}`;
    }

    if (selectedMode === "keep") {
        const keep = document.getElementById("keepColor").value;
        const remove = keep === "BLUE" ? "RED" : "BLUE";
        const bin = document.getElementById("keepBin").value;
        return `KEEP ${keep} ${remove} ${bin}`;
    }
}

function updatePreview() {
    elements.preview.textContent = getCommand();
}

function selectMode(mode) {
    if (!modeForms[mode]) return;

    selectedMode = mode;

    modeTabs.forEach(tab => {
        tab.classList.toggle("active", tab.dataset.mode === mode);
    });

    Object.entries(modeForms).forEach(([key, form]) => {
        if (form) form.classList.toggle("active", key === mode);
    });

    elements.title.textContent = modeInfo[mode].title;
    elements.description.textContent = modeInfo[mode].description;
    elements.currentMode.textContent = mode.toUpperCase();
    elements.taskMode.textContent = mode.toUpperCase();

    updatePreview();
    addLog(`Selected ${mode.toUpperCase()} mode`);
}

modeTabs.forEach(tab => {
    tab.addEventListener("click", () => selectMode(tab.dataset.mode));
});

document.querySelectorAll("input, select").forEach(input => {
    input.addEventListener("input", updatePreview);
    input.addEventListener("change", updatePreview);
});

function addLog(message) {
    if (!elements.logs) return;

    const entry = document.createElement("div");
    entry.className = "log-entry";

    const timeElement = document.createElement("span");
    timeElement.className = "log-time";
    timeElement.textContent = new Date().toLocaleTimeString();

    const messageElement = document.createElement("span");
    messageElement.textContent = message;

    entry.append(timeElement, messageElement);
    elements.logs.prepend(entry);
}

elements.execute.addEventListener("click", () => {
    const command = getCommand();

    if (!rosConnected) {
        addLog("Cannot send command: ROS is disconnected.");
        return;
    }

    if (selectedMode === "manual" &&
        !document.getElementById("manualObject").value) {
        addLog("Please select a detected object ID.");
        return;
    }

    if (command.startsWith("ERROR") || command.includes("[ID]")) {
        addLog(command);
        return;
    }

    commandTopic.publish(new ROSLIB.Message({ data: command }));

    elements.lastCommand.textContent = command;
    document.getElementById("taskStatus").textContent = "Command sent";
    addLog(`Command sent to ROS: ${command}`);
});

selectMode("manual");
addLog("Dashboard initialized. Connecting to ROS...");
