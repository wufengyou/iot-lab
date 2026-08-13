# 開機自動啟動本機預覽

登入 Windows 後自動在背景提供 `docs/`，不跳任何視窗。

**只有這台機器上有效，不影響 repo 的其他使用者。**
如果你只是偶爾要看，直接雙擊 `serve.cmd` 就好，不需要設自啟。

---

## 目前安裝了什麼

| 項目 | 位置 |
|---|---|
| 啟動捷徑 | `%APPDATA%\Microsoft\Windows\Start Menu\Programs\Startup\IoT Lab preview server.lnk` |
| 執行內容 | `C:\WINDOWS\pyw.exe -3 "C:\iot-lab\serve_background.py"` |
| 網址 | <http://127.0.0.1:8765/> |
| 紀錄檔 | `C:\iot-lab\server.log` |

只綁 `127.0.0.1`，**區網上的其他裝置連不到**。

## 怎麼停

```
stop-server.cmd
```

（背景那份沒有主控台可以按 Ctrl+C，所以需要這支。）

## 怎麼取消自啟

**刪掉那個捷徑就好。** 沒有註冊服務、沒有排程工作、沒有改登錄檔。

```powershell
Remove-Item "$([Environment]::GetFolderPath('Startup'))\IoT Lab preview server.lnk"
```

## 怎麼確認它真的在服務

**不要只看 port 有沒有開。** 要實際發一個請求：

```powershell
curl.exe -s -o NUL -w "HTTP %{http_code}`n" http://127.0.0.1:8765/
```

看到 `HTTP 200` 才算數。

---

## 為什麼需要 `serve_background.py`，不能直接叫 `pyw -m http.server`

這是設定過程中真實踩到的坑，記在這裡免得有人「簡化」回去。

`pyw.exe` 沒有主控台，所以 **`sys.stdout` 與 `sys.stderr` 都是 `None`**。
而 `http.server` 每收到一個請求就會寫一行 log 到 stderr ——
於是**第一個請求就在處理程序裡拋出例外，連線被關掉，回應是空的**。

症狀非常有欺騙性：

```
port 8765 serving = True      <- TCP 連得上
curl -> HTTP 000, 0 bytes     <- 但什麼都沒回
```

> **監聽中的 socket 不等於能用的服務。**
> 驗證自啟時務必發一個真的 HTTP 請求，不要只看 `Test-NetConnection`。

`serve_background.py` 因此自己接管 logging：請求寫進 `server.log`，
啟動失敗也寫進去 —— 沒有主控台時，那是錯誤唯一能出現的地方。

它另外做了兩件事：

- **偵測 port 已被占用就不啟動第二份**（兩個伺服器搶同一個 port 會產生
  「有時候好有時候壞」的難查現象）
- **回應加上 `Cache-Control: no-store`**，改 `app.js` 時不會讀到舊快取

## 辦共學時（要讓別人連進來）

自啟這份只給自己用。要開放給現場的學員，另外手動跑：

```
serve.cmd lan
```

會綁 `0.0.0.0` 並在畫面上警告。**活動結束記得關掉那個視窗。**
