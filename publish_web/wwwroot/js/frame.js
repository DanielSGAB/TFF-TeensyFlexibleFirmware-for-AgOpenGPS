// frame.js — start-up. Everything asynchronous starts here, after all other files are loaded
// (a WebSocket message must not arrive before the handlers above exist).
transport.start();
