"""
NL-OpenScenario API Server

A lightweight FastAPI backend that:
  1. Takes a natural language scenario description
  2. Calls the HuggingFace Inference Endpoint to generate JSON
  3. Converts JSON to OpenSCENARIO XOSC using xosc_json_lite.py
  4. Returns both JSON and XOSC to the frontend

Setup:
  pip install fastapi uvicorn httpx jsonschema
  
  Place enhanced_Town01.json in a spawns/ directory next to this file,
  or in the same directory.

Run:
  uvicorn server:app --host 0.0.0.0 --port 8000 --reload

Environment variables:
  HF_ENDPOINT_URL  - Your HuggingFace Inference Endpoint URL
  HF_TOKEN         - Your HuggingFace API token
"""

import os
import json
import re
import logging
from typing import Optional

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import Response
from pydantic import BaseModel
import httpx

from xosc_json_lite import JsonToXoscConverter, ValidationError

# ---- Configuration ----
HF_ENDPOINT_URL = os.environ.get(
    "HF_ENDPOINT_URL",
    "https://YOUR-ENDPOINT-URL.endpoints.huggingface.cloud"
)
HF_TOKEN = os.environ.get("HF_TOKEN", "hf_YOUR_TOKEN_HERE")
# ------------------------

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

app = FastAPI(
    title="NL-OpenScenario API",
    description="Natural Language to CARLA OpenSCENARIO converter",
    version="1.0.0",
)

# Allow frontend to call this API from any origin
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Initialize the XOSC converter once at startup
converter = JsonToXoscConverter()
logger.info(f"XOSC converter loaded with maps: {list(converter.spawn_meta.keys())}")


class GenerateRequest(BaseModel):
    prompt: str
    temperature: float = 0.7
    max_tokens: int = 2048


class ConvertRequest(BaseModel):
    json_scenario: dict


class GenerateResponse(BaseModel):
    json_scenario: dict
    xosc: str
    raw_llm_output: Optional[str] = None


@app.get("/health")
async def health():
    return {"status": "ok", "maps_loaded": list(converter.spawn_meta.keys())}


@app.post("/generate", response_model=GenerateResponse)
async def generate_scenario(req: GenerateRequest):
    """
    Generate a CARLA scenario from natural language.
    Returns both JSON and XOSC.
    """
    if not req.prompt.strip():
        raise HTTPException(status_code=400, detail="Prompt cannot be empty")

    # Step 1: Call HuggingFace endpoint (vLLM uses OpenAI-compatible API)
    logger.info(f"Generating scenario for: {req.prompt[:80]}...")

    # Build the URL - ensure we hit the vLLM completions endpoint
    endpoint_url = HF_ENDPOINT_URL.rstrip("/")
    if not endpoint_url.endswith("/v1/completions"):
        endpoint_url = f"{endpoint_url}/v1/completions"

    try:
        async with httpx.AsyncClient(timeout=180.0) as client:
            hf_response = await client.post(
                endpoint_url,
                headers={
                    "Authorization": f"Bearer {HF_TOKEN}",
                    "Content-Type": "application/json",
                },
                json={
                    "model": "calculator143/llama-carla-merged",
                    "prompt": f"Generate a CARLA driving scenario in JSON format for the following description:\n\n{req.prompt}\n\nJSON:",
                    "max_tokens": req.max_tokens,
                    "temperature": req.temperature,
                },
            )
            hf_response.raise_for_status()
    except httpx.HTTPStatusError as e:
        raise HTTPException(
            status_code=502,
            detail=f"HuggingFace endpoint error: {e.response.status_code} - {e.response.text}",
        )
    except httpx.ConnectError:
        raise HTTPException(
            status_code=503,
            detail="Cannot reach HuggingFace endpoint. Is it running?",
        )

    # Step 2: Parse LLM output to extract JSON
    data = hf_response.json()

    # Handle different response formats (TGI vs vLLM vs default)
    if isinstance(data, list) and len(data) > 0:
        raw_text = data[0].get("generated_text", "")
    elif isinstance(data, dict):
        if "choices" in data:
            raw_text = data["choices"][0].get("text", "")
        else:
            raw_text = data.get("generated_text", "")
    else:
        raise HTTPException(status_code=502, detail=f"Unexpected response format: {data}")

    logger.info(f"LLM output length: {len(raw_text)} chars")

    # Extract JSON from the response
    json_match = re.search(r'\{[\s\S]*\}', raw_text)
    if not json_match:
        raise HTTPException(
            status_code=422,
            detail=f"No valid JSON found in model output. Raw: {raw_text[:500]}",
        )

    try:
        scenario_json = json.loads(json_match.group())
    except json.JSONDecodeError as e:
        raise HTTPException(
            status_code=422,
            detail=f"Failed to parse JSON from model output: {e}",
        )

    # Step 3: Convert JSON to XOSC
    try:
        xosc_content = converter.convert(scenario_json)
    except ValidationError as e:
        raise HTTPException(
            status_code=422,
            detail=f"XOSC conversion validation error: {e}",
        )
    except Exception as e:
        logger.error(f"XOSC conversion failed: {e}", exc_info=True)
        raise HTTPException(
            status_code=500,
            detail=f"XOSC conversion failed: {e}",
        )

    return GenerateResponse(
        json_scenario=scenario_json,
        xosc=xosc_content,
        raw_llm_output=raw_text,
    )


@app.post("/convert")
async def convert_json_to_xosc(req: ConvertRequest):
    """
    Convert an existing JSON scenario to XOSC (no LLM call).
    Useful if you already have the JSON and just want the XOSC.
    """
    try:
        xosc_content = converter.convert(req.json_scenario)
    except ValidationError as e:
        raise HTTPException(status_code=422, detail=f"Validation error: {e}")
    except Exception as e:
        raise HTTPException(status_code=500, detail=f"Conversion error: {e}")

    return Response(
        content=xosc_content,
        media_type="application/xml",
        headers={"Content-Disposition": "attachment; filename=scenario.xosc"},
    )


if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=8000)
