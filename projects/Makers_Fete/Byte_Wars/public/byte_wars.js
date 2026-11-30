// State
let currentMode = "Medium";
let totalSeconds = 120 * 60;

// Decoding happens on the server (decoder.py) so the logic is never sent to the browser.
async function decodeOnServer(msg, mode) {
    const res = await fetch('/api/decode', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ msg: msg, mode: mode })
    });
    if (!res.ok) throw new Error('Server error ' + res.status);
    const data = await res.json();
    return data.result;
}

// --- UI Interactions ---
const timerDisplay = document.getElementById('timer');
const msgInput = document.getElementById('msgInput');
const historyBox = document.getElementById('historyBox');
const settingsBtn = document.getElementById('settingsBtn');
const settingsModal = document.getElementById('settingsModal');
const cancelSettings = document.getElementById('cancelSettings');
const saveSettings = document.getElementById('saveSettings');
const timeInput = document.getElementById('timeInput');
const modeBtn = document.getElementById('modeBtn');

modeBtn.addEventListener('click', () => {
    currentMode = currentMode === "Medium" ? "Easy" : "Medium";
    modeBtn.textContent = `Mode: ${currentMode}`;
});

function updateTimerDisplay() {
    let h = Math.floor(totalSeconds / 3600);
    let m = Math.floor((totalSeconds % 3600) / 60);
    let s = totalSeconds % 60;
    timerDisplay.textContent =
        String(h).padStart(2, '0') + ":" +
        String(m).padStart(2, '0') + ":" +
        String(s).padStart(2, '0');
}

const timerInterval = setInterval(() => {
    if (totalSeconds > 0) {
        totalSeconds--;
        updateTimerDisplay();
    }
}, 1000);

msgInput.addEventListener('keydown', function(e) {
    if (e.key === 'Enter') {
        const val = msgInput.value;
        if (val.trim() !== '') {
            const mode = currentMode;

            // Add the entry immediately so history stays in the order messages were entered,
            // then fill in the output once the server replies.
            const item = document.createElement('div');
            item.className = 'history-item';
            item.innerHTML = `
                <div class="history-input">&gt; ${escapeHtml(val)}</div>
                <div class="history-output"></div>
            `;
            const outputEl = item.querySelector('.history-output');
            historyBox.appendChild(item);
            historyBox.scrollTop = historyBox.scrollHeight;
            msgInput.value = '';

            decodeOnServer(val, mode)
                .then(result => { outputEl.textContent = result; })
                .catch(() => { outputEl.textContent = '[connection error - try again]'; })
                .finally(() => { historyBox.scrollTop = historyBox.scrollHeight; });
        }
    }
});

settingsBtn.addEventListener('click', () => settingsModal.style.display = 'flex');
cancelSettings.addEventListener('click', () => settingsModal.style.display = 'none');

saveSettings.addEventListener('click', () => {
    const mins = parseInt(timeInput.value);
    if (!isNaN(mins) && mins > 0) {
        totalSeconds = mins * 60;
        updateTimerDisplay();
    }
    settingsModal.style.display = 'none';
});

function escapeHtml(str) {
    return str.replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;");
}

updateTimerDisplay();
