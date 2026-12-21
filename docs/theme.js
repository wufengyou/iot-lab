/* 暗色／亮色切換（所有頁面共用）。
   預設暗色：使用者反映亮頁面看久了眼睛不舒服；各頁的 CSS 本來就有 [data-theme="dark"] 這組配色，
   以前只在作業系統設成暗色時才會套用。這支在 <head> 裡同步執行，頁面一畫出來就是暗的（不會先閃白）。
   右上角的按鈕可以切回亮色，選擇記在這個瀏覽器的 localStorage。 */
(function () {
  var KEY = "iotlab-theme";
  var saved = null;
  try { saved = localStorage.getItem(KEY); } catch (e) {}
  var theme = saved === "light" ? "light" : "dark";
  document.documentElement.setAttribute("data-theme", theme);
  document.documentElement.style.colorScheme = theme;   // 捲軸、表單元件也跟著變色

  function apply(t) {
    theme = t;
    document.documentElement.setAttribute("data-theme", t);
    document.documentElement.style.colorScheme = t;
    try { localStorage.setItem(KEY, t); } catch (e) {}
    btn.textContent = t === "dark" ? "☀ 亮色" : "☾ 暗色";
    window.dispatchEvent(new CustomEvent("themechange", { detail: t }));   // 有 canvas 的頁面可以聽這個重畫
  }
  var btn;
  document.addEventListener("DOMContentLoaded", function () {
    btn = document.createElement("button");
    btn.type = "button";
    btn.title = "切換暗色／亮色";
    btn.style.cssText = "position:fixed;bottom:12px;right:12px;z-index:9999;padding:4px 10px;font-size:13px;" +
      "border-radius:16px;border:1px solid #888;background:rgba(127,127,127,.18);color:inherit;cursor:pointer;opacity:.85";
    btn.onclick = function () { apply(theme === "dark" ? "light" : "dark"); };
    document.body.appendChild(btn);
    apply(theme);
  });
})();
