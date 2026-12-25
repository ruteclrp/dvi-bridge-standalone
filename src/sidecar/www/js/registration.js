const panel = document.createElement("section");
panel.className = "registration-panel";
panel.setAttribute("aria-label", "Pump registration");
const status = document.createElement("p");
status.setAttribute("role", "status");
const link = document.createElement("a");
link.target = "_blank";
link.rel = "noopener noreferrer";
link.hidden = true;
const button = document.createElement("button");
button.textContent = "Register pump";
panel.append(status, link, button);

async function api(path, options) {
  const response = await fetch(path, options);
  if (!response.headers.get("content-type")?.includes("application/json")) {
    throw new Error("Unable to read registration status. Reload the page or check the sidecar logs.");
  }
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || "Registration request failed.");
  return data;
}

function render(data) {
  link.hidden = true;
  button.hidden = false;
  button.disabled = false;
  if (data.state === "registered") {
    status.textContent = "Pump registered. Remote access is configured.";
    button.hidden = true;
  } else if (data.state === "error") {
    status.textContent = data.message;
    button.textContent = "Retry registration";
  } else if (data.state === "pending") {
    status.textContent = `Registration code: ${data.user_code}. Sign in to the owner portal and confirm your details.`;
    const url = new URL(data.verification_uri);
    if (url.protocol !== "https:") throw new Error("Invalid owner portal link.");
    link.href = url.href;
    link.textContent = "Open owner registration portal";
    link.hidden = false;
    button.hidden = true;
  } else if (["provisioning", "installing"].includes(data.state)) {
    status.textContent = "Approved. Configuring remote access...";
    button.hidden = true;
  } else {
    status.textContent = "Register this pump to enable remote access. Local operation does not require registration.";
  }
  if (data.message && data.state !== "error") status.textContent += ` ${data.message}`;
}

button.addEventListener("click", async () => {
  button.disabled = true;
  try {
    render(await api("/api/registration/start", {
      method: "POST", headers: { "Content-Type": "application/json" }, body: "{}",
    }));
  } catch (error) {
    status.textContent = error.message;
    button.disabled = false;
  }
});

window.addEventListener("DOMContentLoaded", async () => {
  // Remote owner and maker views must not expose the local registration controls.
  if (location.hostname.includes("-owner.")) return;
  try {
    const response = await fetch("/api/registration");
    if (response.status === 403) return;
    if (!response.ok) throw new Error("Unable to load registration status.");
    render(await response.json());
    document.body.prepend(panel);
  } catch (error) {
    status.textContent = error.message;
    document.body.prepend(panel);
  }
  setInterval(async () => {
    try { render(await api("/api/registration")); }
    catch (error) { status.textContent = error.message; }
  }, 5000);
});
