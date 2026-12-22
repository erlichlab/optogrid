/**
 * Real-time opto dialog: hold keyboard keys to drive LEDs live.
 *
 * Opening the dialog enables RT stim on the device (optogrid.rtStim = 1); closing it (Close button
 * or Esc) disables it. Every change of the held keys or of the parameters sends one frame
 * (optogrid.rtParam = led_selection, period_ms, pulse_width_ms, amplitude); the backend keeps
 * re-sending it to the device every RT_FRAME_MS until it changes.
 */
const RT_KEYMAP_URL = 'rt_keymap.json';
const RT_FRAME_MS = 15;        // Firmware RT tick (= BLE connection interval); a new frame restarts the pulse train
const RT_MAX_TIME_MS = 65.535; // period / pulse width are uint16 microseconds on the device
// Hidden "LED scan": hold Space to cycle through all 64 LEDs at 100 us each (6.4 ms per sweep)
const RT_SCAN_KEY_CODE = 'Space';
const RT_SCAN_MASK = (1n << 64n) - 1n;
const RT_SCAN_PERIOD_MS = 0.1;
const RT_SCAN_PULSE_WIDTH_MS = 0.1;

class RtOptoController {
    constructor(app) {
        this.app = app;
        this.el = {
            dialog: document.getElementById('rt-dialog'),
            closeButton: document.getElementById('rt-close-button'),
            amplitude: document.getElementById('rt-amplitude-input'),
            period: document.getElementById('rt-period-input'),
            pulseWidth: document.getElementById('rt-pulse-width-input'),
            allowance: document.getElementById('rt-allowance'),
            keys: document.getElementById('rt-active-keys'),
            pad: document.getElementById('rt-key-pad'),
        };
        this.map = new BrainMapVisualization('rt-brain-map-canvas', { interactive: false, scale: 1.5 });

        this.keyToBit = new Map();   // keyboard key (event.key, case-sensitive) -> LED bit 0-63
        this.keymapReady = false;
        // Held keys by physical key (event.code), in press order. Tracking event.code means a key is
        // released correctly even if Shift changes between keydown ('q') and keyup ('Q').
        this.held = new Map();
        this.scanning = false;       // Space held: LED scan overrides the held keys
        this.enabled = false;
        this.params = null;          // Last valid { amplitude, period, pulseWidth }
        this.allowance = 0;
        this.frameDirty = false;
        this.pumping = null;         // Promise while frames are being sent
        this.lastSent = null;

        this.el.closeButton.addEventListener('click', () => this.el.dialog.close());
        this.el.dialog.addEventListener('close', () => this.disable());
        for (const input of [this.el.amplitude, this.el.period, this.el.pulseWidth]) {
            input.addEventListener('input', () => this.onParamsChanged());
        }
        // Clicking anywhere outside the inputs hands the keyboard back to stimulation
        this.el.pad.addEventListener('pointerdown', () => this.el.pad.focus());
        window.addEventListener('keydown', (e) => this.onKeyDown(e));
        window.addEventListener('keyup', (e) => this.onKeyUp(e));
        // Keyup is lost when the window loses focus: release everything rather than leave LEDs on
        window.addEventListener('blur', () => this.releaseAll());
        document.addEventListener('visibilitychange', () => this.releaseAll());

        this.readParams();
        this.loadKeymap();
    }

    async loadKeymap() {
        try {
            const response = await fetch(RT_KEYMAP_URL, { cache: 'no-store' });
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            const keymap = await response.json();
            const labels = new Array(64).fill('');
            for (const [key, led] of Object.entries(keymap.keys)) {
                if (!Number.isInteger(led) || led < 1 || led > 64) {
                    throw new Error(`key '${key}' maps to invalid LED ${led}`);
                }
                if (labels[led - 1]) {
                    throw new Error(`LED ${led} mapped twice ('${labels[led - 1]}' and '${key}')`);
                }
                this.keyToBit.set(key, led - 1);
                labels[led - 1] = key;
            }
            this.map.setLedLabels(labels);
            this.keymapReady = true;
            const unmapped = labels.filter(label => !label).length;
            if (unmapped) this.app.log(`RT key map: ${unmapped} LEDs have no key`);
        } catch (error) {
            this.app.log(`RT key map (${RT_KEYMAP_URL}) failed to load: ${error.message}`);
        }
    }

    async open() {
        if (!this.keymapReady) {
            this.app.log('Real-time opto unavailable: key map not loaded');
            return;
        }
        if (!this.params) {
            this.app.log('Real-time opto: fix the amplitude / period / pulse width first');
        }
        this.app.log('Enabling real-time opto...');
        let response;
        try {
            response = await this.app.zmqClient.sendRequest('optogrid.rtStim = 1');
        } catch (error) {
            this.app.log(`Real-time opto enable failed: ${error.message}`);
            return;
        }
        if (!response.includes('RT stim enabled')) {
            this.app.log(`Real-time opto enable failed: ${response}`);
            return;
        }
        this.app.log('Real-time opto ON: hold keys to stimulate, close the dialog to stop');

        this.enabled = true;
        this.held.clear();
        this.scanning = false;
        this.lastSent = null;
        // Same stereotaxic alignment and broken-LED overlay as the main map
        this.map.setLed2Ap(this.app.brainMap.led2Position.ap);
        this.map.updateLedCheckOverlay(this.app.brainMap.ledCheckMask);
        this.update();
        this.el.dialog.showModal();
        this.el.pad.focus();
    }

    async disable() {
        if (!this.enabled) return;
        this.enabled = false;
        this.held.clear();
        this.scanning = false;
        this.update();
        await this.pumping;   // Let an in-flight frame finish so the disable is the last command
        try {
            const response = await this.app.zmqClient.sendRequest('optogrid.rtStim = 0');
            this.app.log(response.includes('RT stim disabled') ? 'Real-time opto OFF'
                                                                : `Real-time opto disable: ${response}`);
        } catch (error) {
            this.app.log(`Real-time opto disable failed: ${error.message}`);
        }
    }

    isTextEntry(target) {
        return target instanceof HTMLInputElement;
    }

    onKeyDown(event) {
        if (!this.enabled || event.ctrlKey || event.metaKey || event.altKey) return;
        if (this.isTextEntry(event.target)) {
            if (event.key === 'Enter') this.el.pad.focus();  // Done editing: back to stimulation
            return;
        }
        if (event.code === RT_SCAN_KEY_CODE) {
            event.preventDefault();   // Also stops Space from clicking the focused Close button
            if (!this.scanning) {
                this.scanning = true;
                this.update();
            }
            return;
        }
        const bit = this.keyToBit.get(event.key);
        if (bit === undefined) return;
        event.preventDefault();
        if (event.repeat || this.held.has(event.code)) return;
        this.held.set(event.code, { key: event.key, bit });
        this.update();
    }

    onKeyUp(event) {
        if (!this.enabled) return;
        if (event.code === RT_SCAN_KEY_CODE) {
            event.preventDefault();
            if (this.scanning) {
                this.scanning = false;
                this.update();
            }
            return;
        }
        if (this.held.delete(event.code)) {
            event.preventDefault();
            this.update();
        }
    }

    releaseAll() {
        if (this.enabled && (this.held.size || this.scanning)) {
            this.held.clear();
            this.scanning = false;
            this.update();
        }
    }

    onParamsChanged() {
        this.readParams();
        this.update();
    }

    // Validate the inputs; invalid values are flagged and the last valid parameters stay in use
    readParams() {
        const amplitude = Number(this.el.amplitude.value);
        const period = Number(this.el.period.value);
        const pulseWidth = Number(this.el.pulseWidth.value);
        const checks = [
            [this.el.amplitude, this.el.amplitude.value !== '' && Number.isInteger(amplitude) && amplitude >= 0 && amplitude <= 100],
            [this.el.period, this.el.period.value !== '' && period >= 0 && period <= RT_MAX_TIME_MS],
            [this.el.pulseWidth, this.el.pulseWidth.value !== '' && pulseWidth > 0 && pulseWidth <= RT_MAX_TIME_MS],
        ];
        for (const [input, ok] of checks) input.classList.toggle('invalid', !ok);
        if (checks.every(([, ok]) => ok)) {
            this.params = { amplitude, period, pulseWidth };
        }

        // All selected LEDs are pulsed one after another inside each period, and every new frame
        // restarts the train, so they must fit in min(period, frame). Period 0 = one burst per frame.
        if (this.params) {
            const spanMs = Math.min(this.params.period > 0 ? this.params.period : RT_FRAME_MS, RT_FRAME_MS);
            this.allowance = Math.min(64, Math.floor(spanMs / this.params.pulseWidth + 1e-9));
            this.el.allowance.textContent = this.allowance > 0
                ? `Max keys at once: ${this.allowance}  (${spanMs} ms / ${this.params.pulseWidth} ms pulse)`
                : `No keys allowed: pulse width is longer than ${spanMs} ms`;
        } else {
            this.allowance = 0;
            this.el.allowance.textContent = 'Fix the highlighted values';
        }
    }

    // Held keys -> lit LEDs (first `allowance` distinct LEDs in press order) and blocked LEDs
    update() {
        if (this.scanning) {
            this.activeMask = RT_SCAN_MASK;
            this.map.updateLedState(RT_SCAN_MASK, 0n);
            this.el.keys.textContent = 'On: LED scan (all 64 LEDs, 100 us each)';
            this.scheduleFrame();
            return;
        }
        let active = 0n;
        let blocked = 0n;
        let count = 0;
        const activeKeys = [];
        const blockedKeys = [];
        for (const { key, bit } of this.held.values()) {
            const mask = 1n << BigInt(bit);
            if (active & mask) continue;
            if (count < this.allowance) {
                active |= mask;
                count++;
                activeKeys.push(key);
            } else {
                blocked |= mask;
                blockedKeys.push(key);
            }
        }
        this.activeMask = active;
        this.map.updateLedState(active, blocked);
        this.el.keys.textContent = (activeKeys.length ? `On: ${activeKeys.join(' ')}` : 'On: none') +
            (blockedKeys.length ? `   Over limit: ${blockedKeys.join(' ')}` : '');
        this.scheduleFrame();
    }

    frameCommand() {
        const { amplitude, period, pulseWidth } = this.scanning
            ? { amplitude: this.params?.amplitude ?? 0, period: RT_SCAN_PERIOD_MS, pulseWidth: RT_SCAN_PULSE_WIDTH_MS }
            : this.params ?? { amplitude: 0, period: 0, pulseWidth: 0 };
        return `optogrid.rtParam = ${this.activeMask}, ${period}, ${pulseWidth}, ${amplitude}`;
    }

    // Send the latest frame; while one is in flight, further changes collapse into one follow-up
    scheduleFrame() {
        if (!this.enabled) return;
        this.frameDirty = true;
        if (!this.pumping) {
            this.pumping = this.pump().finally(() => { this.pumping = null; });
        }
    }

    async pump() {
        while (this.enabled && this.frameDirty) {
            this.frameDirty = false;
            const command = this.frameCommand();
            if (command === this.lastSent) continue;
            try {
                const response = await this.app.zmqClient.sendRequest(command);
                if (response === 'RT param set') {
                    this.lastSent = command;
                } else {
                    this.app.log(`RT frame: ${response}`);
                }
            } catch (error) {
                this.app.log(`RT frame send failed: ${error.message}`);
            }
        }
    }
}
