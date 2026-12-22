/**
 * Main application logic for OptoGrid Dashboard
 */
const LED2_AP_STORAGE_KEY = 'optogrid.led2Ap';

class OptoGridApp {
    constructor() {
        this.deviceList = [];
        this.selectedDevice = null;
        this.charUuidMap = {};
        this.charWritableMap = {};
        this.ledSelectionValue = 0n; // Use BigInt for uint64_t compatibility
        this.itemCounter = 0;
        this.currentBatteryVoltage = null;
        this.imuEnableState = false;
        this.shamLedState = false;
        this.statusLedState = false;
        this.connectionStatus = 'disconnected';
        
        this.initializeElements();
        this.setupEventListeners();
        this.initializeLog();

        // Initialize GATT table with defaults
        this.initializeDefaultGattTable();
        
        // Initialize brain map and IMU visualization
        this.brainMap = new BrainMapVisualization('brain-map-canvas');
        this.restoreLed2Ap();
        this.imuVisualization = new IMUVisualization('imu-3d-canvas', 'imu-plot-canvas');
        
        // Initialize ZMQ client 
        this.zmqClient = new ZMQClient();
        this.zmqClient.onPubMessage = this.handleZMQMessage.bind(this); // PUB/SUB messages

        // Real-time opto dialog (keyboard-driven stimulation)
        this.rtOpto = new RtOptoController(this);

        // Sync with backend state on page load (with delay for ZMQ initialization)
        setTimeout(() => {
            this.syncWithBackendState();
        }, 600);
    }
    
    initializeElements() {
        // Get references to all UI elements
        this.elements = {
            scanButton: document.getElementById('scan-button'),
            devicesCombo: document.getElementById('devices-combo'),
            connectButton: document.getElementById('connect-button'),
            readButton: document.getElementById('read-button'),
            writeButton: document.getElementById('write-button'),
            triggerButton: document.getElementById('trigger-button'),
            stopButton: document.getElementById('stop-button'),
            rtOptoButton: document.getElementById('rt-opto-button'),
            logText: document.getElementById('log-text'),
            shamLedButton: document.getElementById('sham-led-button'),
            imuEnableButton: document.getElementById('imu-enable-button'),
            statusLedButton: document.getElementById('status-led-button'),
            batteryVoltageButton: document.getElementById('battery-voltage-button'),
            readuLEDCheckButton: document.getElementById('read-uLEDCheck-button'),
            readLastStimButton: document.getElementById('read-lastStim-button'),
            clearLedsButton: document.getElementById('clear-leds-button'),
            led2ApInput: document.getElementById('led2-ap-input'),
            led2DefaultButton: document.getElementById('led2-default-button'),
            batteryFill: document.getElementById('battery-fill'),
            batteryText: document.getElementById('battery-text'),
            gattTableBody: document.getElementById('gatt-table-body')
        };
    }

    initializeDefaultGattTable() {
    // Create default CSV data with characteristic ranges/placeholders
    const defaultGattCsv = `Service,Characteristic,UUID,Value,Unit
    Opto Control,Sequence Length,56781600-5678-1234-1234-5678abcdeff0,1~10,count
    Opto Control,LED Selection,56781601-5678-1234-1234-5678abcdeff0,0~2^64,bitmap
    Opto Control,Duration,56781602-5678-1234-1234-5678abcdeff0,0~65535,ms
    Opto Control,Period,56781603-5678-1234-1234-5678abcdeff0,0~65535,ms
    Opto Control,Pulse Width,56781604-5678-1234-1234-5678abcdeff0,0~65535,ms
    Opto Control,Amplitude,56781605-5678-1234-1234-5678abcdeff0,0~100,%
    Opto Control,PWM Frequency,56781606-5678-1234-1234-5678abcdeff0,0~2^32,Hz
    Opto Control,Ramp Up Time,56781607-5678-1234-1234-5678abcdeff0,0~65535,ms
    Opto Control,Ramp Down Time,56781608-5678-1234-1234-5678abcdeff0,0~65535,ms`;

    // Populate the GATT table with default values
    this.parseAndPopulateGattTable(defaultGattCsv, true);
    this.log('GATT table initialized with defaults (awaiting device data)');
    }
        
    setupEventListeners() {
        // Device control buttons
        this.elements.scanButton.addEventListener('click', () => this.startScan());
        this.elements.connectButton.addEventListener('click', () => this.connectToDevice());
        
        // Control buttons
        this.elements.readButton.addEventListener('click', () => this.readAllValues());
        this.elements.writeButton.addEventListener('click', () => this.writeValues());
        this.elements.triggerButton.addEventListener('click', () => this.sendTrigger());
        this.elements.stopButton.addEventListener('click', () => this.sendStop());
        this.elements.rtOptoButton.addEventListener('click', () => this.rtOpto.open());

        // LED state buttons
        this.elements.shamLedButton.addEventListener('click', () => this.toggleShamLed());
        this.elements.imuEnableButton.addEventListener('click', () => this.toggleImuEnable());
        this.elements.statusLedButton.addEventListener('click', () => this.toggleStatusLed());
        
        // Additional control buttons
        this.elements.batteryVoltageButton.addEventListener('click', () => this.readBatteryVoltage());
        this.elements.readuLEDCheckButton.addEventListener('click', () => this.readuLEDCheck());
        this.elements.readLastStimButton.addEventListener('click', () => this.readLastStim());
        this.elements.clearLedsButton.addEventListener('click', () => this.clearLedSelection());
        this.elements.led2ApInput.addEventListener('input', () => this.updateLed2Ap());
        this.elements.led2DefaultButton.addEventListener('click', () => this.resetLed2Ap());
        
        // GATT table interactions
        this.elements.gattTableBody.addEventListener('dblclick', (e) => this.editCharacteristicValue(e));
    }
    
    initializeLog() {
        this.log('OptoGrid GUI initialized');
        this.log('Web interface ready');
        this.log('Waiting for backend connection...');
    }
    
    syncWithBackendState() {
        // Check if backend has an active connection and sync state
        this.log('Syncing with backend state...');
        
        // Try to get current device status from backend
        this.zmqClient.sendRequest('optogrid.status')
            .then(response => {
                if (response.includes('Connected')) {
                    // Extract device name from status if available
                    const deviceMatch = response.match(/Connected to (.+)/);
                    const deviceName = deviceMatch ? deviceMatch[1].trim() : 'Unknown Device';
                    
                    this.log(`Found existing connection to ${deviceName}`);
                    this.connectionStatus = 'connected';
                    this.setControlButtonsEnabled(true);
                    
                    // Sync device data
                    return this.zmqClient.sendRequest('optogrid.gattread');
                } else {
                    this.log('No active device connection found');
                    return null;
                }
            })
            .then(response => {
                if (response) {
                    // Parse and populate GATT table with current values
                    this.parseAndPopulateGattTable(response);
                    this.updateDeviceStatus(response);
                    
                    this.log('State synchronized with backend');
                } else {
                    this.log('Ready for new connection');
                }
            })
            .catch(error => {
                this.log(`Backend sync failed: ${error}`);
                this.log('Starting in disconnected state');
            });
    }
    
    syncLedSelectionFromGattData(csvData) {
        try {
            const lines = csvData.trim().split('\n');
            const dataLines = lines.slice(1); // Skip header
            
            dataLines.forEach(line => {
                const columns = line.split(',');
                if (columns.length >= 4) {
                    const characteristic = columns[1].trim();
                    const value = columns[3].trim();
                    
                    if (characteristic === 'LED Selection') {
                        // Update LED selection from backend data
                        try {
                            // Extract last value if it's an array
                            const lastValue = this.getLastArrayValue(value);
                            this.ledSelectionValue = BigInt(lastValue);
                            this.brainMap.updateLedSelection(this.ledSelectionValue);
                            this.log(`LED Selection synced: ${this.ledSelectionValue}`);
                        } catch (e) {
                            this.log(`Error parsing LED Selection from backend: ${value}`);
                        }
                        return;
                    }
                }
            });
        } catch (error) {
            this.log(`Error syncing LED selection: ${error}`);
        }
    }
    
    log(message, maxLines = 100) {
        const timestamp = new Date().toTimeString().split(' ')[0];
        const formattedMessage = `[${timestamp}] ${message}`;
        
        const logText = this.elements.logText;
        logText.value += formattedMessage + '\n';
        
        // Limit log size
        const lines = logText.value.split('\n');
        if (lines.length > maxLines) {
            logText.value = lines.slice(-maxLines).join('\n');
        }
        
        // Auto-scroll to bottom
        logText.scrollTop = logText.scrollHeight;
    }
    
    // Device control methods
    startScan() {
        this.log('Scanning for devices containing "O"...');
        this.elements.scanButton.disabled = true;
        this.elements.devicesCombo.innerHTML = '<option value="">Scanning...</option>';
        
        // Send scan command to backend via ZMQ
        this.zmqClient.sendRequest('optogrid.scan')
            .then(response => {
                this.onScanComplete(response);
            })
            .catch(error => {
                this.log(`Scan failed: ${error}`);
                this.elements.scanButton.disabled = false;
                this.elements.devicesCombo.innerHTML = '<option value="">Scan failed</option>';
            });
    }
    
    onScanComplete(response) {
        this.elements.scanButton.disabled = false;
        
        // Parse ZMQ response - backend returns newline-separated device strings
        let devices = [];
        try {
            if (typeof response === 'string') {
                if (response.trim() === 'No BLE devices found') {
                    devices = [];
                } else {
                    // Split by newlines and filter out empty lines
                    const deviceLines = response.split('\n').filter(line => line.trim() !== '');
                    devices = deviceLines.map(line => {
                        // Parse "DeviceName (Address)" format
                        const match = line.match(/^(.+?)\s*\(([^)]+)\)$/);
                        if (match) {
                            return {
                                name: match[1].trim(),
                                address: match[2].trim()
                            };
                        } else {
                            // Fallback for simple device name
                            return {
                                name: line.trim(),
                                address: 'Unknown'
                            };
                        }
                    });
                }
            } else if (Array.isArray(response)) {
                devices = response;
            }
        } catch (error) {
            this.log(`Error parsing scan response: ${error}`);
            devices = [];
        }
        
        this.deviceList = devices;
        
        const combo = this.elements.devicesCombo;
        combo.innerHTML = '<option value="">Select device...</option>';
        
        if (devices.length > 0) {
            devices.forEach((device, index) => {
                const option = document.createElement('option');
                option.value = device.name;
                // Display only device name, not the address
                option.textContent = device.name;
                combo.appendChild(option);
            });
            this.elements.connectButton.disabled = false;
            this.log(`Found ${devices.length} Bluetooth devices`);
        } else {
            this.log('No Bluetooth devices found');
            this.elements.connectButton.disabled = true;
        }
    }
    
    connectToDevice() {
        const selectedDeviceName = this.elements.devicesCombo.value;
        if (selectedDeviceName === '') return;
        
        // Find the selected device from the list
        this.selectedDevice = this.deviceList.find(device => 
            (device.name === selectedDeviceName) || (device === selectedDeviceName)
        ) || { name: selectedDeviceName };
        
        this.log(`Connecting to ${selectedDeviceName}...`);
        this.elements.connectButton.disabled = true;
        this.elements.scanButton.disabled = true;
        this.connectionStatus = 'connecting';
        
        // Send connect command to backend via ZMQ using device UUID/address
        const deviceAddress = this.selectedDevice.address || selectedDeviceName;
        this.zmqClient.sendRequest(`optogrid.connect = ${deviceAddress}`)
            .then(response => {
                if (response.includes('Connected') || response.includes('success')) {
                    this.onConnected(selectedDeviceName, this.selectedDevice.address || 'Unknown');
                } else {
                    this.onConnectionFailed(response);
                }
            })
            .catch(error => {
                this.onConnectionFailed(`Connection error: ${error}`);
            });
    }
    
    onConnected(name, address) {
        this.log(`Connected to ${name}`);
        this.connectionStatus = 'connected';
        this.elements.connectButton.disabled = false;
        this.elements.scanButton.disabled = false;
        
        // Enable control buttons
        this.setControlButtonsEnabled(true);
        
        // Populate GATT table with Opto Control Parameters and update device status
        this.zmqClient.sendRequest('optogrid.gattread')
            .then(response => {
                this.parseAndPopulateGattTable(response);
                this.updateDeviceStatus(response);
            })
            .catch(error => {
                this.log(`GATT read failed: ${error}`);
                // Fallback to empty table or error display
                this.elements.gattTableBody.innerHTML = '<tr><td colspan="4">Failed to read GATT table</td></tr>';
            });
    }
    
    onConnectionFailed(error) {
        this.log(`Connection failed: ${error}`);
        this.connectionStatus = 'disconnected';
        this.elements.connectButton.disabled = false;
        this.elements.scanButton.disabled = false;
    }
    
    onDisconnected() {
        this.log('Device disconnected');
        this.connectionStatus = 'disconnected';
        this.elements.connectButton.disabled = false;
        this.elements.scanButton.disabled = false;
        
        // Disable control buttons
        this.setControlButtonsEnabled(false);
    }
    
    setControlButtonsEnabled(enabled) {
        this.elements.readButton.disabled = !enabled;
        this.elements.writeButton.disabled = !enabled;
        this.elements.triggerButton.disabled = !enabled;
        this.elements.stopButton.disabled = !enabled;
        this.elements.rtOptoButton.disabled = !enabled;
        this.elements.shamLedButton.disabled = !enabled;
        this.elements.imuEnableButton.disabled = !enabled;
        this.elements.statusLedButton.disabled = !enabled;
        this.elements.batteryVoltageButton.disabled = !enabled;
        this.elements.readuLEDCheckButton.disabled = !enabled;
        this.elements.readLastStimButton.disabled = !enabled;
    }
    
    
    readAllValues() {
        this.log('Reading all values...');
        this.elements.readButton.disabled = true;
        
        // Send GATT read command to refresh the table
        this.zmqClient.sendRequest('optogrid.gattread')
            .then(response => {
                this.parseAndPopulateGattTable(response);
                this.updateDeviceStatus(response);
                this.elements.readButton.disabled = false;
                this.log('Read all complete');
            })
            .catch(error => {
                this.log(`GATT read failed: ${error}`);
                this.elements.readButton.disabled = false;
            });
    }
    
    writeValues() {
        this.log('Writing modified values...');
        this.elements.writeButton.disabled = true;
        
        // Collect the full Opto Control Settings from the table
        const optoSettings = this.collectOptoSettings();
        
        if (Object.keys(optoSettings).length === 0) {
            this.log('No modified values to write');
            this.elements.writeButton.disabled = false;
            return;
        }
        
        // Debug: Log the collected settings to verify BigInt preservation
        // if (optoSettings.led_selection) {
        //     this.log(`LED Selection value being sent: ${optoSettings.led_selection} (type: ${typeof optoSettings.led_selection})`);
        // }
        
        // Send optogrid.program command first
        this.zmqClient.sendRequest('optogrid.program')
            .then(response => {
                if (response === 'Ready for program data') {
                    // Send the OptoSetting data as JSON
                    return this.zmqClient.sendRequest(JSON.stringify(optoSettings));
                } else {
                    throw new Error(`Unexpected response: ${response}`);
                }
            })
            .then(response => {
                if (response.includes('Opto Programmed')) {
                    this.log(`Successfully wrote ${Object.keys(optoSettings).length} values`);
                    // Refresh the table to show updated values
                    return this.zmqClient.sendRequest('optogrid.gattread');
                } else {
                    throw new Error(`Programming failed: ${response}`);
                }
            })
            .then(response => {
                // Update the table with fresh values
                this.parseAndPopulateGattTable(response);
                this.updateDeviceStatus(response);
                this.elements.writeButton.disabled = false;
                this.log('Write complete, table refreshed');
            })
            .catch(error => {
                this.log(`Write failed: ${error}`);
                this.elements.writeButton.disabled = false;
            });
    }
    
    collectOptoSettings() {
        const optoSettings = {};
        const writableCells = this.elements.gattTableBody.querySelectorAll('.writable-cell');
        
        // Mapping from characteristic names to OptoSetting keys
        const charToSettingMap = {
            'Sequence Length': 'sequence_length',
            'LED Selection': 'led_selection', 
            'Duration': 'duration',
            'Period': 'period',
            'Pulse Width': 'pulse_width',
            'Amplitude': 'amplitude',
            'PWM Frequency': 'pwm_frequency',
            'Ramp Up Time': 'ramp_up',
            'Ramp Down Time': 'ramp_down'
        };
        
        writableCells.forEach(cell => {
            const value = cell.textContent.trim();
            if (value === '') return; // Skip empty write values
            
            // Get the characteristic name from the same row
            const row = cell.closest('tr');
            const charCell = row.querySelector('td:first-child');
            const charName = charCell.textContent.trim();
            
            const settingKey = charToSettingMap[charName];

            if (settingKey) {
                let convertedValue;
                
                // Check if value is array-like (contains comma or space separator)
                const isArrayInput = value.includes(',') || 
                                    (value.includes(' ') && !value.includes('.'));
                
                if (isArrayInput) {
                    // Parse as array
                    const separator = value.includes(',') ? ',' : ' ';
                    const arrayValues = value.split(separator).map(v => v.trim());
                    
                    if (settingKey === 'led_selection') {
                        // Keep as string array for precision
                        convertedValue = arrayValues.map(v => v);
                    } else {
                        // Parse as numbers
                        convertedValue = arrayValues.map(v => {
                            return settingKey === 'sequence_length' || settingKey === 'amplitude' 
                                ? parseInt(v) 
                                : parseFloat(v);
                        }).filter(v => !isNaN(v));
                    }
                } else {
                    // Single value
                    if (settingKey === 'led_selection') {
                        convertedValue = value;
                    } else if (settingKey === 'sequence_length' || settingKey === 'amplitude') {
                        convertedValue = parseInt(value);
                    } else {
                        convertedValue = parseFloat(value);
                    }
                }
                
                if (settingKey === 'led_selection' || !isNaN(convertedValue) || Array.isArray(convertedValue)) {
                    optoSettings[settingKey] = convertedValue;
                }
            }
        });
        
        return optoSettings;
    }
    
    sendTrigger() {
        this.log('Sending trigger...');
        this.elements.triggerButton.disabled = true;
        
        // Send trigger command to backend via ZMQ
        this.zmqClient.sendRequest('optogrid.trigger')
            .then(response => {
                if (response.includes('Opto Triggered')) {
                    this.log('Trigger sent successfully');
                } else {
                    this.log(`Trigger response: ${response}`);
                }
                this.elements.triggerButton.disabled = false;
            })
            .catch(error => {
                this.log(`Trigger failed: ${error}`);
                this.elements.triggerButton.disabled = false;
            });
    }
    
    sendStop() {
        this.log('Stopping stimulation...');
        this.zmqClient.sendRequest('optogrid.stopStim')
            .then(response => {
                this.log(response.includes('Opto Stopped') ? 'Stimulation stopped' : `Stop response: ${response}`);
            })
            .catch(error => {
                this.log(`Stop failed: ${error}`);
            });
    }

    toggleShamLed() {
        this.shamLedState = !this.shamLedState;
        this.updateLedButtonState(this.elements.shamLedButton, this.shamLedState);
        
        // Send toggleShamLED command via ZMQ (assuming similar pattern to toggleStatusLED)
        const state = this.shamLedState ? 1 : 0;
        this.zmqClient.sendRequest(`optogrid.toggleShamLED = ${state}`)
            .then(response => {
                const expectedResponse = this.shamLedState ? 'Sham LED turned on' : 'Sham LED turned off';
                if (response.includes(expectedResponse)) {
                    this.log(`SHAM LED: ${this.shamLedState ? 'True' : 'False'}`);
                } else {
                    this.log(`SHAM LED response: ${response}`);
                }
            })
            .catch(error => {
                this.log(`SHAM LED toggle failed: ${error}`);
                // Revert state on error
                this.shamLedState = !this.shamLedState;
                this.updateLedButtonState(this.elements.shamLedButton, this.shamLedState);
            });
    }
    
    toggleImuEnable() {
        const newState = !this.imuEnableState;
        
        // Send appropriate IMU command based on new state
        const command = newState ? 'optogrid.enableIMU' : 'optogrid.disableIMU';
        const expectedResponse = newState ? 'IMU enabled' : 'IMU disabled';
        
        this.log(`Sending command: ${command} (current state: ${this.imuEnableState}, new state: ${newState})`);
        
        this.zmqClient.sendRequest(command)
            .then(response => {
                if (response.includes(expectedResponse)) {
                    this.imuEnableState = newState;
                    this.updateLedButtonState(this.elements.imuEnableButton, this.imuEnableState);
                    this.log(`IMU Enable: ${this.imuEnableState ? 'True' : 'False'}`);
                } else {
                    this.log(`IMU response: ${response}`);
                    // Keep button state as is since command didn't work as expected
                }
            })
            .catch(error => {
                this.log(`IMU toggle failed: ${error}`);
                // Keep button state as is on error
            });
    }
    
    toggleStatusLed() {
        this.statusLedState = !this.statusLedState;
        this.updateLedButtonState(this.elements.statusLedButton, this.statusLedState);
        
        // Send toggleStatusLED command via ZMQ (following MATLAB pattern)
        const state = this.statusLedState ? 1 : 0;
        this.zmqClient.sendRequest(`optogrid.toggleStatusLED = ${state}`)
            .then(response => {
                const expectedResponse = this.statusLedState ? 'Status LED turned on' : 'Status LED turned off';
                if (response.includes(expectedResponse)) {
                    this.log(`STATUS LED: ${this.statusLedState ? 'True' : 'False'}`);
                } else {
                    this.log(`STATUS LED response: ${response}`);
                }
            })
            .catch(error => {
                this.log(`STATUS LED toggle failed: ${error}`);
                // Revert state on error
                this.statusLedState = !this.statusLedState;
                this.updateLedButtonState(this.elements.statusLedButton, this.statusLedState);
            });
    }
    
    updateLedButtonState(button, isActive) {
        if (isActive) {
            button.classList.add('active');
        } else {
            button.classList.remove('active');
        }
    }
    
    readBatteryVoltage() {
        this.log('Reading battery voltage...');
        this.elements.batteryVoltageButton.disabled = true;
        
        // Send battery read command to backend via ZMQ
        this.zmqClient.sendRequest('optogrid.readbattery')
            .then(response => {
                // Parse battery response: "DeviceName Battery Voltage = XXXX mV"
                const voltageMatch = response.match(/Battery Voltage = (\d+) mV/);
                if (voltageMatch) {
                    const voltage = parseInt(voltageMatch[1]);
                    this.updateBatteryDisplay(voltage);
                    this.log(`Battery: ${voltage} mV`);
                } else {
                    this.log(`Battery response: ${response}`);
                }
                this.elements.batteryVoltageButton.disabled = false;
            })
            .catch(error => {
                this.log(`Battery read failed: ${error}`);
                this.elements.batteryVoltageButton.disabled = false;
            });
    }
    
    readuLEDCheck() {
        this.log('Reading uLED check...');
        this.elements.readuLEDCheckButton.disabled = true;
        
        // Send uLED check command to backend via ZMQ
        this.zmqClient.sendRequest('optogrid.readuLEDCheck')
            .then(response => {
                // Parse uLED response: "DeviceName uLED Check = VALUE"
                const uledMatch = response.match(/uLED Check = (.+)$/);
                if (uledMatch) {
                    const uledValue = uledMatch[1].trim();
                    this.log(`uLED Check: ${uledValue}`);
                    // Update brain map with uLED check value if needed
                    if (this.brainMap && typeof this.brainMap.updateLedCheckOverlay === 'function') {
                        // Parse as BigInt to handle uint64_t values properly
                        try {
                            const bigIntValue = uledValue.startsWith('0x') ? 
                                BigInt(uledValue) : BigInt(uledValue);
                            this.brainMap.updateLedCheckOverlay(bigIntValue);
                        } catch (e) {
                            // If parsing fails, just log the value
                        }
                    }
                } else {
                    this.log(`uLED response: ${response}`);
                }
                this.elements.readuLEDCheckButton.disabled = false;
            })
            .catch(error => {
                this.log(`uLED Check read failed: ${error}`);
                this.elements.readuLEDCheckButton.disabled = false;
            });
    }
    
    readLastStim() {
        this.log('Reading last stim time...');
        this.elements.readLastStimButton.disabled = true;
        
        // Send last stim read command to backend via ZMQ
        this.zmqClient.sendRequest('optogrid.readlastStim')
            .then(response => {
                // Parse last stim response: "Last Stim Time: XXXX ms"
                const lastStimMatch = response.match(/Last Stim Time: (\d+) ms/);
                if (lastStimMatch) {
                    const lastStimValue = lastStimMatch[1];
                    this.log(`Last Stim Time: ${lastStimValue} ms`);
                } else {
                    this.log(`Last Stim response: ${response}`);
                }
                this.elements.readLastStimButton.disabled = false;
            })
            .catch(error => {
                this.log(`Last Stim read failed: ${error}`);
                this.elements.readLastStimButton.disabled = false;
            });
    }
    
    updateBatteryDisplay(voltage) {
        this.currentBatteryVoltage = voltage;
        const minVoltage = 3500;
        const maxVoltage = 4200;
        const percentage = Math.max(0, Math.min(100, ((voltage - minVoltage) / (maxVoltage - minVoltage)) * 100));
        
        this.elements.batteryFill.style.width = `${percentage}%`;
        this.elements.batteryText.textContent = `${voltage} mV`;
    }
    
    updateDeviceStatus(gattData = null) {
        // Parse device states from provided GATT data 
        if (gattData) {
            this.parseDeviceStates(gattData);
        } 
        
        // Read battery voltage
        this.readBatteryVoltage();
        
        // Read uLED check
        this.readuLEDCheck();

        // Sync LED selection from GATT data to brainMap
        this.syncLedSelectionFromGattData(gattData);
    }
    
    parseDeviceStates(csvData) {
        try {
            // Parse CSV response to get LED and IMU states
            const lines = csvData.trim().split('\n');
            const dataLines = lines.slice(1); // Skip header
            
            dataLines.forEach(line => {
                const columns = line.split(',');
                if (columns.length >= 5) {
                    const characteristic = columns[1].trim();
                    const value = columns[3].trim();
                    
                    // Update button states based on device values
                    switch (characteristic) {
                        case 'Status LED state':
                            const statusState = value.toLowerCase() === 'true' || value === '1';
                            if (this.statusLedState !== statusState) {
                                this.statusLedState = statusState;
                                this.updateLedButtonState(this.elements.statusLedButton, this.statusLedState);
                            }
                            break;
                            
                        case 'Sham LED state':
                            const shamState = value.toLowerCase() === 'true' || value === '1';
                            if (this.shamLedState !== shamState) {
                                this.shamLedState = shamState;
                                this.updateLedButtonState(this.elements.shamLedButton, this.shamLedState);
                            }
                            break;
                            
                        case 'IMU Enable':
                            const imuState = value.toLowerCase() === 'true' || value === '1';
                            if (this.imuEnableState !== imuState) {
                                this.imuEnableState = imuState;
                                this.updateLedButtonState(this.elements.imuEnableButton, this.imuEnableState);
                            }
                            break;
                    }
                }
            });
        } catch (error) {
            this.log(`Error parsing device states: ${error}`);
        }
    }
    
    
    parseAndPopulateGattTable(csvData, init = false) {
        this.elements.gattTableBody.innerHTML = '';
        
        try {
            // Parse CSV response from backend
            const lines = csvData.trim().split('\n');
            
            // Skip header line (Service,Characteristic,UUID,Value,Unit)
            // Table displays: Parameter | Current Value | Write Value | Unit
            // (Service column omitted, Characteristic becomes Parameter)
            const dataLines = lines.slice(1);
            
            let displayedRows = 0;
            
            dataLines.forEach(line => {
                // Parse CSV line
                const columns = line.split(',');
                if (columns.length >= 5) {
                    const service = columns[0].trim(); //Intentionally not used in table display
                    const characteristic = columns[1].trim();
                    const uuid = columns[2].trim();
                    const value = columns[3].trim();
                    const unit = columns[4].trim();
                    
                    // Skip error entries
                    if (value.startsWith('ERROR:')) {
                        this.log(`GATT read error for ${characteristic}: ${value}`);
                        return;
                    }
                    
                    // Skip device state characteristics from table display
                    if (characteristic === 'Status LED state' || 
                        characteristic === 'Sham LED state' || 
                        characteristic === 'IMU Enable') {
                        return;
                    }
                    
                    const row = document.createElement('tr');
                    
                    // Parameter cell (use characteristic name)
                    const paramCell = document.createElement('td');
                    paramCell.textContent = characteristic;
                    row.appendChild(paramCell);
                    
                    // Value cell - display arrays with readable formatting
                    const valueCell = document.createElement('td');
                    valueCell.textContent = this.formatArrayValue(value);
                    row.appendChild(valueCell);
                    
                    // Write value cell (empty for now, could be made editable)
                    const writeCell = document.createElement('td');
                    writeCell.textContent = '';
                    // Make certain characteristics writable
                    if (this.isWritableCharacteristic(characteristic)) {
                        if (init) {
                            writeCell.textContent = ' '; // Start with 
                        }   
                        else {
                        writeCell.textContent = this.formatArrayValue(value); // Use current value as default
                        }
                        writeCell.classList.add('writable-cell');
                        writeCell.setAttribute('data-uuid', uuid); // Store UUID for writing
                    }
                    row.appendChild(writeCell);
                    
                    // Unit cell (fix Pulse Width unit)
                    const unitCell = document.createElement('td');
                    let displayUnit = unit;
                    unitCell.textContent = displayUnit;
                    row.appendChild(unitCell);
                    
                    this.elements.gattTableBody.appendChild(row);
                    displayedRows++;
                }
            });
            
            this.log(`GATT table populated with ${displayedRows} characteristics`);
            
        } catch (error) {
            this.log(`Error parsing GATT table: ${error}`);
            this.elements.gattTableBody.innerHTML = '<tr><td colspan="4">Error parsing GATT data</td></tr>';
        }
    }
    
    // Helper method to format array values for display
    formatArrayValue(value) {
        // If value contains spaces, format as readable array
        if (value.includes(' ')) {
            const arr = value.split(' ').map(v => v.trim());
            return arr.length > 1 ? `${arr.join(', ')}` : value;
        }
        return value;
    }

    // Characteristics that can be arrays (when sequence_length >= 2)
    isArrayCapableCharacteristic(charName) {
        const arrayCapableChars = [
            'LED Selection',
            'Duration', 
            'Period',
            'Pulse Width',
            'Amplitude',
            'PWM Frequency',
            'Ramp Up Time',
            'Ramp Down Time'
        ];
        return arrayCapableChars.includes(charName);
    }

    isWritableCharacteristic(charName) {
        // Define which characteristics are writable
        const writableChars = [
            'LED Selection',
            'Duration', 
            'Period',
            'Pulse Width',
            'Amplitude',
            'PWM Frequency',
            'Ramp Up Time',
            'Ramp Down Time',
            'IMU Enable',
            'Status LED state',
            'Sham LED state',
            'Sequence Length'
        ];
        return writableChars.includes(charName);
    }
    
    editCharacteristicValue(event) {
        const cell = event.target;
        if (!cell.classList.contains('writable-cell')) return;
        
        const currentValue = cell.textContent;
        const row = cell.closest('tr');
        const charCell = row.querySelector('td:first-child');
        const charName = charCell.textContent.trim();
        
        let prompt_text = 'Enter new value:';
        if (this.isArrayCapableCharacteristic(charName)) {
            prompt_text = 'Enter value(s) - single value or space-separated for array:';
        }
        
        const newValue = prompt(prompt_text, currentValue);
        
        if (newValue !== null && newValue !== currentValue) {
            // Normalize input: support both comma and space separators
            const normalizedValue = this.normalizeArrayInput(newValue);
            cell.textContent = this.formatArrayValue(normalizedValue);
            this.log(`Set write value for ${charName}: ${newValue}`);
            
            // Special handling for Sequence Length changes
            if (charName === 'Sequence Length') {
                try {
                    const newSequenceLength = parseInt(normalizedValue);
                    if (newSequenceLength > 0) {
                        this.populateArrayWriteCells(newSequenceLength);
                        this.log(`Sequence length set to ${newSequenceLength}, write values updated`);
                    }
                    else {
                        // populate with empty cells
                        this.populateArrayWriteCells(0);
                    }
                } catch (error) {
                    this.log(`Error processing Sequence Length change: ${error}`);
                }
            }

            // Update brain map if LED Selection changed
            if (charName === 'LED Selection') {
                try {
                    // Handle both single value and array
                    const lastValue = this.getLastArrayValue(newValue);
                    this.ledSelectionValue = BigInt(lastValue);
   
                    this.brainMap.updateLedSelection(this.ledSelectionValue);
                    this.log(`LED Selection updated: ${this.ledSelectionValue}`);
                } catch (error) {
                    this.log(`Error parsing LED Selection value: ${error}`);
                }
            }
        }
    }

    // Helper: Normalize input to space-separated format (converts commas to spaces)
    normalizeArrayInput(value) {
        // If contains commas, convert to space-separated
        if (value.includes(',')) {
            return value.split(',').map(v => v.trim()).join(' ');
        }
        // If contains multiple spaces, clean them up
        return value.trim().replace(/\s+/g, ' ');
    }

    // Helper: Get first value from potentially multi-value string
    getFirstArrayValue(value) {
        const separator = value.includes(',') ? ',' : ' ';
        return value.split(separator)[0].trim();
    }

    // Helper: Get last value from potentially multi-value string
    getLastArrayValue(value) {
        // Handle both space and comma-separated values
        const separator = value.includes(',') ? ',' : ' ';
        const values = value.split(separator).map(v => v.trim()).filter(v => v !== '');
        return values.length > 0 ? values[values.length - 1] : value;
    }

    // Helper: Populate write cells when Sequence Length changes
    populateArrayWriteCells(sequenceLength) {
        const rows = this.elements.gattTableBody.querySelectorAll('tr');
        rows.forEach(row => {
            const charCell = row.querySelector('td:first-child');
            if (!charCell) return;
            
            const charName = charCell.textContent.trim();
            
            // Skip non-array-capable characteristics and Sequence Length itself
            if (!this.isArrayCapableCharacteristic(charName) || charName === 'Sequence Length') {
                return;
            }
            
            // Get the current value cell
            const valueCell = row.querySelector('td:nth-child(2)');
            if (!valueCell) return;
            
            const currentValue = valueCell.textContent.trim();
            
            // Extract first value from current value (could be single or array)
            const firstValue = this.getFirstArrayValue(currentValue);
            
            // Create array with n copies of first value
            const arrayValuesStr = Array(sequenceLength).fill(firstValue).join(' ');

            // Update write cell
            const writeCell = row.querySelector('td:nth-child(3)');
            if (writeCell && writeCell.classList.contains('writable-cell')) {
                writeCell.textContent = this.formatArrayValue(arrayValuesStr);
                this.log(`Updated ${charName} write value to: ${arrayValuesStr}`);
            }
        });
    }
        
    // Handle ZMQ PUB messages from backend
    handleZMQMessage(topic, data) {
        try {
            switch (topic) {
                case 'IMU':
                    if (data.type === 'imu_update') {
                        // Update IMU visualization with roll, pitch, yaw
                        this.imuVisualization.updateIMU(data.roll, data.pitch, data.yaw, data.raw_imu_data);
                        // Log IMU data occasionally (every 100th update to avoid spam)
                        // if (Math.random() < 0.01) { // 1% chance to log
                        //     this.log(`IMU Update - Roll: ${data.roll.toFixed(1)}°, Pitch: ${data.pitch.toFixed(1)}°, Yaw: ${data.yaw.toFixed(1)}°`);
                        // }
                    }
                    break;

                case 'GUI':
                    // Handle GUI-specific messages (battery updates, device logs, etc.)
                    switch (data.type) {
                        case 'device_log':
                            this.log(`Device: ${data.message}`);
                            break;
                        case 'battery_update':
                            this.updateBatteryDisplay(data.voltage);
                            break;
                        case 'led_check':
                            this.brainMap.updateLedCheckOverlay(data.value);
                            break;
                        default:
                            this.log(`GUI message: ${data.type}`);
                            break;
                    }
                    break;

                default:
                    this.log(`Received unhandled ZMQ topic: ${topic}`);
                    break;
            }
        } catch (e) {
            console.error('Error handling ZMQ message:', e);
            console.log('Topic:', topic, 'Data:', data);
        }
    }
    
    // LED toggle from brain map
    onLedClicked(bitPosition) {
        this.ledSelectionValue ^= (1n << BigInt(bitPosition));
        this.brainMap.updateLedSelection(this.ledSelectionValue);
        this.log(`LED ${bitPosition+1} toggled. Selection: ${this.ledSelectionValue}`);
        
        // Update LED Selection value in GATT table
        this.updateLedSelectionInGattTable();
    }
    
    // LED 2 AP alignment is saved per browser so it survives page reloads
    restoreLed2Ap() {
        let saved = null;
        try {
            saved = localStorage.getItem(LED2_AP_STORAGE_KEY);
        } catch (e) {
            console.warn('Could not read saved LED 2 AP:', e);
        }
        const ap = parseFloat(saved);
        if (Number.isFinite(ap)) {
            this.elements.led2ApInput.value = ap;
            this.brainMap.setLed2Ap(ap);
        }
    }

    updateLed2Ap() {
        const ap = parseFloat(this.elements.led2ApInput.value);
        if (!Number.isFinite(ap)) return;
        this.brainMap.setLed2Ap(ap);
        try {
            localStorage.setItem(LED2_AP_STORAGE_KEY, String(ap));
        } catch (e) {
            console.warn('Could not save LED 2 AP:', e);
        }
    }

    resetLed2Ap() {
        const ap = this.brainMap.defaultLed2Position.ap;
        this.elements.led2ApInput.value = ap;
        this.brainMap.setLed2Ap(ap);
        try {
            localStorage.removeItem(LED2_AP_STORAGE_KEY);
        } catch (e) {
            console.warn('Could not clear saved LED 2 AP:', e);
        }
        this.log(`LED 2 AP reset to default (${ap} mm)`);
    }

    clearLedSelection() {
        this.ledSelectionValue = 0n;
        this.brainMap.updateLedSelection(this.ledSelectionValue);
        this.log('LED selection cleared');
        this.updateLedSelectionInGattTable();
    }

    updateLedSelectionInGattTable() {
        // Find the LED Selection row in the GATT table and update its value
        const rows = this.elements.gattTableBody.querySelectorAll('tr');
        rows.forEach(row => {
            const charCell = row.querySelector('td:first-child');
            if (charCell && charCell.textContent.trim() === 'LED Selection') {
                // Update write cell only - replace last value with current LED selection
                const writeCell = row.querySelector('td:nth-child(3)');
                if (writeCell && writeCell.classList.contains('writable-cell')) {
                    const currentWriteValue = writeCell.textContent.trim();
                    
                    // If it's an array, replace last value; if single, just update it
                    if (currentWriteValue.includes(' ') || currentWriteValue.includes(',')) {
                        const separator = currentWriteValue.includes(' ') ? ' ' : ',';
                        const values = currentWriteValue.split(separator).map(v => v.trim());
                        values[values.length - 1] = String(this.ledSelectionValue); // Replace last value
                        writeCell.textContent = values.join(' ');
                    } else {
                        // Single value - just update it
                        writeCell.textContent = String(this.ledSelectionValue);
                    }

                }
            }
        });
    }
}

// Initialize the application when the page loads
document.addEventListener('DOMContentLoaded', () => {
    window.optoGridApp = new OptoGridApp();
});