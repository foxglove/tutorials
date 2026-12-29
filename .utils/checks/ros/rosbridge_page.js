// Opens a rosbridge example page like a browser does, and prints what the reader would see.
const { JSDOM, VirtualConsole } = require("jsdom");

const console_ = new VirtualConsole();
console_.on("jsdomError", (error) => console.log("page error:", error.message));

JSDOM.fromFile(process.argv[2], { runScripts: "dangerously", resources: "usable", virtualConsole: console_ }).then(
  ({ window: { document } }) => {
    let shown;
    setInterval(() => {
      const messages = [...document.querySelectorAll("#messages li")].map((item) => item.textContent);
      const text = `status: ${document.getElementById("status").textContent}, messages: ${messages.slice(0, 3)}`;
      if (text !== shown) console.log((shown = text));
    }, 100);
  },
);
