(() => {
  const qs = new URLSearchParams(window.location.search);
  const port = String(window.location.port || "");
  const host = window.location.hostname || "localhost";
  const proto = window.location.protocol === "https:" ? "https:" : "http:";

  const hostedOnMec = port === "8090" || window.location.pathname.startsWith("/boost");
  const hostedOn2wd = !hostedOnMec;

  const default2wdBase = hostedOn2wd ? "" : `${proto}//${host}:8080`;
  const defaultMecBase = hostedOnMec ? "" : `${proto}//${host}:8090`;

  function cleanBase(raw, fallback) {
    const v = String(raw || "").trim().replace(/\/+$/, "");
    if (!v) return fallback;
    if (v === "same-origin") return "";
    if (!/^https?:\/\//i.test(v)) return `${proto}//${v}`;
    return v;
  }

  const state = {
    view: qs.get("view") || localStorage.getItem("fleet_view_v2") || (hostedOnMec ? "mecanum" : "2wd"),
    keyFocus: qs.get("keys") || localStorage.getItem("fleet_key_focus") || (hostedOnMec ? "mecanum" : "2wd"),
    base2wd: qs.has("host2wd")
      ? cleanBase(qs.get("host2wd"), default2wdBase)
      : (hostedOn2wd ? "" : cleanBase(localStorage.getItem("fleet_2wd_base"), default2wdBase)),
    baseMec: qs.has("hostMec")
      ? cleanBase(qs.get("hostMec"), defaultMecBase)
      : (hostedOnMec ? "" : cleanBase(localStorage.getItem("fleet_mec_base"), defaultMecBase)),
  };

  function toWsUrl(httpBase, path) {
    if (!httpBase) {
      const wsProto = window.location.protocol === "https:" ? "wss:" : "ws:";
      return `${wsProto}//${window.location.host}${path}`;
    }
    return httpBase.replace(/^http:/i, "ws:").replace(/^https:/i, "wss:") + path;
  }

  function applyViewAndFocusDom() {
    document.body.dataset.fleetView = state.view;
    document.body.dataset.keyFocus = state.keyFocus;

    document.querySelectorAll("[data-fleet-tab]").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.fleetTab === state.view);
    });
    document.querySelectorAll("[data-key-target]").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.keyTarget === state.keyFocus);
    });

    const p2 = document.getElementById("panel-2wd");
    const pm = document.getElementById("panel-mecanum");
    if (p2) p2.classList.toggle("fleet-hidden", state.view === "mecanum");
    if (pm) pm.classList.toggle("fleet-hidden", state.view === "2wd");

    const toggleMecBtn = document.getElementById("toggleMecanumBtn");
    if (toggleMecBtn) {
      toggleMecBtn.textContent = state.view === "2wd" ? "+ Mecanum" : "2WD Only";
      toggleMecBtn.classList.toggle("active", state.view !== "2wd");
    }

    if (state.view !== "2wd" && !window.__mecanumScriptLoaded) {
      window.__mecanumScriptLoaded = true;
      const s = document.createElement("script");
      s.src = "/static/mecanum_twin.js";
      document.body.appendChild(s);
    }

    requestAnimationFrame(() => {
      window.dispatchEvent(new Event("resize"));
      if (typeof window.resizeRover2wd3d === "function") window.resizeRover2wd3d();
      if (typeof window.resizeMecanum3d === "function") window.resizeMecanum3d();
    });
  }

  window.FLEET_CONFIG = {
    isHostedOn2wd: () => hostedOn2wd,
    isHostedOnMec: () => hostedOnMec,
    getView: () => state.view,
    getKeyFocus: () => state.keyFocus,
    get2wdHttpBase: () => state.base2wd,
    getMecanumHttpBase: () => state.baseMec,
    get2wdWsUrl: () => toWsUrl(state.base2wd, "/ws"),
    getMecanumWsUrl: () => toWsUrl(state.baseMec, "/ws/telemetry"),
    shouldControl2wdKeys: () => {
      if (state.view === "2wd") return true;
      if (state.view === "mecanum") return false;
      return state.keyFocus === "2wd";
    },
    shouldControlMecanumKeys: () => {
      if (state.view === "mecanum") return true;
      if (state.view === "2wd") return false;
      return state.keyFocus === "mecanum";
    },
    setView: (view) => {
      if (!["split", "2wd", "mecanum"].includes(view)) return;
      state.view = view;
      localStorage.setItem("fleet_view_v2", view);
      if (view === "2wd" || view === "mecanum") {
        state.keyFocus = view;
        localStorage.setItem("fleet_key_focus", view);
      }
      applyViewAndFocusDom();
    },
    setKeyFocus: (target) => {
      if (target !== "2wd" && target !== "mecanum") return;
      state.keyFocus = target;
      localStorage.setItem("fleet_key_focus", target);
      applyViewAndFocusDom();
    },
    applyEndpoints: (b2wd, bmec) => {
      state.base2wd = hostedOn2wd && !b2wd ? "" : cleanBase(b2wd, default2wdBase);
      state.baseMec = hostedOnMec && !bmec ? "" : cleanBase(bmec, defaultMecBase);
      if (!hostedOn2wd) localStorage.setItem("fleet_2wd_base", state.base2wd);
      if (!hostedOnMec) localStorage.setItem("fleet_mec_base", state.baseMec);
      window.location.reload();
    },
    triggerEstopAll: () => {
      if (typeof window.trigger2wdEstop === "function") window.trigger2wdEstop();
      const eb = document.getElementById("estopBtn");
      if (eb) eb.click();
      if (typeof window.triggerMecanumEstop === "function") window.triggerMecanumEstop();
    },
  };

  window.addEventListener("DOMContentLoaded", () => {
    const in2wd = document.getElementById("fleetEndpoint2wd");
    const inMec = document.getElementById("fleetEndpointMec");
    if (in2wd) in2wd.value = state.base2wd || window.location.origin;
    if (inMec) inMec.value = state.baseMec || window.location.origin;

    document.querySelectorAll("[data-fleet-tab]").forEach((btn) => {
      btn.addEventListener("click", () => {
        window.FLEET_CONFIG.setView(btn.dataset.fleetTab);
        btn.blur();
      });
    });
    document.querySelectorAll("[data-key-target]").forEach((btn) => {
      btn.addEventListener("click", () => {
        window.FLEET_CONFIG.setKeyFocus(btn.dataset.keyTarget);
        btn.blur();
      });
    });
    const applyBtn = document.getElementById("fleetApplyEndpointsBtn");
    if (applyBtn) {
      applyBtn.addEventListener("click", () => {
        const b2 = in2wd ? (in2wd.value === window.location.origin && hostedOn2wd ? "" : in2wd.value) : "";
        const bm = inMec ? (inMec.value === window.location.origin && hostedOnMec ? "" : inMec.value) : "";
        window.FLEET_CONFIG.applyEndpoints(b2, bm);
      });
    }
    const estopAllBtn = document.getElementById("fleetEstopAllBtn");
    if (estopAllBtn) {
      estopAllBtn.addEventListener("click", () => {
        window.FLEET_CONFIG.triggerEstopAll();
        estopAllBtn.blur();
      });
    }
    const toggleMecBtn = document.getElementById("toggleMecanumBtn");
    if (toggleMecBtn) {
      toggleMecBtn.addEventListener("click", () => {
        window.FLEET_CONFIG.setView(state.view === "2wd" ? "split" : "2wd");
        toggleMecBtn.blur();
      });
    }
    applyViewAndFocusDom();
  });
})();
