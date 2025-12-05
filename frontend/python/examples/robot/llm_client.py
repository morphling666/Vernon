import requests

url = "https://gino-unoutraged-unstringently.ngrok-free.dev/api/chat"
data = {
    "model": "gpt-oss:120b-cloud",
    "messages": [{
        "role": "user",
        "content": "Hello"
    }]
}

response = requests.post(url, json=data, stream=True)

# Collect all content chunks
full_text = ""
for line in response.iter_lines(decode_unicode=True):
    if line.strip():  # skip empty lines
        try:
            chunk = line.strip()
            chunk_json = None
            try:
                chunk_json = eval(
                    chunk)  # simple parsing, your line looks like dict string
            except Exception:
                import json
                chunk_json = json.loads(chunk)
            msg = chunk_json.get("message", {})
            full_text += msg.get("content", "")
            if chunk_json.get("done", False):
                break
        except Exception:
            continue

print("LLM final reply:\n", full_text)
