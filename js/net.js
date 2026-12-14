/**
 * Lightweight WebSocket Multiplayer Client for Project I.G.I. 3v3 Squad Mode
 * Connects to /ws on the same host:port as the Tornado server.
 */

export class SquadNetClient {
  constructor(handlers) {
    this.handlers = handlers;
    this.ws = null;
    this.clientId = null;
    this.hostId = null;
    this.connected = false;
    this._reconnectTimer = null;
    this._pingTimer = null;
  }

  get isHost() {
    return !this.connected || (this.clientId !== null && this.clientId === this.hostId);
  }

  connect() {
    if (this._reconnectTimer) { clearTimeout(this._reconnectTimer); this._reconnectTimer = null; }
    const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const url = `${proto}//${window.location.host}/ws`;
    try {
      this.ws = new WebSocket(url);
    } catch {
      this.connected = false;
      this.handlers.onOffline?.();
      this._scheduleReconnect();
      return;
    }

    this.ws.onopen = () => {
      this.connected = true;
      this.handlers.onConnect?.();
      if (this._pingTimer) clearInterval(this._pingTimer);
      this._pingTimer = setInterval(() => {
        if (this.ws && this.ws.readyState === WebSocket.OPEN) {
          this.ws.send('{"type":"ping"}');
        }
      }, 20000);
    };

    this.ws.onmessage = (ev) => {
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch {
        return;
      }
      if (msg.type === 'welcome') {
        this.clientId = msg.clientId;
        this.hostId = msg.hostId;
        this.handlers.onRoster?.(msg.roster);
      } else if (msg.type === 'roster') {
        this.hostId = msg.hostId;
        this.handlers.onRoster?.(msg);
      } else if (msg.type === 'claim_result') {
        this.handlers.onClaimResult?.(msg);
      } else if (msg.type === 'state') {
        this.handlers.onRemoteState?.(msg);
      } else if (msg.type === 'bot_batch') {
        this.handlers.onBotBatch?.(msg.bots || []);
      } else if (msg.type === 'fire') {
        this.handlers.onRemoteFire?.(msg);
      } else if (msg.type === 'damage') {
        this.handlers.onDamage?.(msg);
      } else if (msg.type === 'respawn') {
        this.handlers.onRespawn?.(msg);
      } else if (msg.type === 'rematch') {
        this.handlers.onRematch?.();
      }
    };

    this.ws.onclose = () => {
      this.connected = false;
      if (this._pingTimer) { clearInterval(this._pingTimer); this._pingTimer = null; }
      this.handlers.onOffline?.();
      this._scheduleReconnect();
    };
    this.ws.onerror = () => {
      this.connected = false;
    };
  }

  _scheduleReconnect() {
    if (this._reconnectTimer) return;
    this._reconnectTimer = setTimeout(() => {
      this._reconnectTimer = null;
      this.connect();
    }, 2500);
  }

  send(obj) {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(obj));
    }
  }
}
