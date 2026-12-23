"""Loopback image classification with NVIDIA Cosmos3-Edge's reasoning tower."""

import argparse
import base64
import io
import os
from pathlib import Path

import torch
import uvicorn
from fastapi import FastAPI, HTTPException
from PIL import Image
from transformers import AutoProcessor, Cosmos3EdgeForConditionalGeneration

MODEL = "cosmos3-edge"


def application(directory, threads):
    torch.set_num_threads(threads)
    processor = AutoProcessor.from_pretrained(directory, local_files_only=True)
    model = Cosmos3EdgeForConditionalGeneration.from_pretrained(
        directory, local_files_only=True, dtype=torch.float32, attn_implementation="sdpa"
    ).eval()
    app = FastAPI(docs_url=None, redoc_url=None)

    @app.get("/v1/models")
    async def models():
        return {"data": [{"id": MODEL}]}

    @app.post("/v1/chat/completions")
    async def answer(payload: dict):
        # A single local client, one image at a time. Never dereference a URL.
        try:
            if payload["model"] != MODEL:
                raise ValueError
            text, picture = payload["messages"][0]["content"]
            uri = picture["image_url"]["url"]
            prefix = "data:image/jpeg;base64,"
            if not uri.startswith(prefix) or len(uri) > 1_000_000 or len(text["text"]) > 600:
                raise ValueError
            jpeg = base64.b64decode(uri[len(prefix) :], validate=True)
            image = Image.open(io.BytesIO(jpeg), formats=("JPEG",))
            if image.width * image.height > 640 * 480:
                raise ValueError
            image = image.convert("RGB")
            image.thumbnail((352, 224))
        except (KeyError, ValueError, TypeError, OSError, IndexError) as err:
            raise HTTPException(400, "Expected a local camera frame and a short question") from err
        prompt = [
            {
                "role": "user",
                "content": [
                    {"type": "image", "image": image},
                    {"type": "text", "text": text["text"]},
                ],
            }
        ]
        with torch.inference_mode():
            inputs = processor.apply_chat_template(
                prompt,
                add_generation_prompt=True,
                enable_thinking=False,
                tokenize=True,
                return_dict=True,
                return_tensors="pt",
            )
            tokens = model.generate(**inputs, max_new_tokens=8, do_sample=False)
            reply = processor.decode(
                tokens[0, inputs.input_ids.shape[1] :], skip_special_tokens=True
            )
        return {"choices": [{"message": {"role": "assistant", "content": reply.strip()}}]}

    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--threads", type=int, default=6)
    parser.add_argument("--port", type=int, default=18200)
    args = parser.parse_args()
    uvicorn.run(
        application(Path(os.getenv("GROENIE_MODELS", "build/nvidia")) / "cosmos", args.threads),
        host="127.0.0.1",
        port=args.port,
    )
