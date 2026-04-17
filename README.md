# NL-OpenScenario API

FastAPI backend that converts natural language driving scenario descriptions into CARLA-compatible JSON and OpenSCENARIO (XOSC) files.

Powered by a fine-tuned Llama 3.2 3B Instruct model.

## Deploy to Render (Free)

1. Fork/push this repo to your GitHub
2. Go to [render.com](https://render.com) and sign up with GitHub
3. Click **New > Web Service**
4. Connect this repo
5. Render will auto-detect the Dockerfile
6. Add environment variables:
   - `HF_ENDPOINT_URL` = your HuggingFace Inference Endpoint URL
   - `HF_TOKEN` = your HuggingFace API token
7. Click **Deploy**

## API Endpoints

- `GET /health` - Health check
- `POST /generate` - Natural language prompt to JSON + XOSC
- `POST /convert` - JSON to XOSC (no LLM call)

## Local Development

```bash
pip install -r requirements.txt
export HF_ENDPOINT_URL="https://your-endpoint.endpoints.huggingface.cloud"
export HF_TOKEN="hf_your_token"
uvicorn server:app --reload
```
