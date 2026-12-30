"""Check messages against the official VDA 5050 2.1.0 JSON schemas (needs jsonschema)."""
import json
from functools import cache
from pathlib import Path

import jsonschema

DIR = Path(__file__).resolve().parent.parent / "schemas"


@cache
def validator(name):
    schema = json.loads((DIR / f"{name}.schema").read_text())
    return jsonschema.validators.validator_for(schema)(schema)


def check(topic, message):
    validator(topic.rsplit("/", 1)[-1]).validate(message)
