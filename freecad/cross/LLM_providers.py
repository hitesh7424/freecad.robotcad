"""LLM Provider abstraction layer for RobotCAD.

Supports OpenAI (ChatGPT), Google (Gemini), Anthropic (Claude), OpenRouter,
Ollama, and RouterAI providers for LLM API calls.
"""

from __future__ import annotations

import time
from typing import Optional, Callable

import FreeCAD as fc

try:
    import requests
except ImportError:
    requests = None

from .wb_utils import get_workbench_param, set_workbench_param

# Preference keys for LLM settings
PREF_LLM_PROVIDER = 'llm_provider'
PREF_OPENAI_API_KEY = 'openai_api_key'
PREF_OPENAI_MODEL = 'openai_model'
PREF_GOOGLE_API_KEY = 'google_api_key'
PREF_GOOGLE_MODEL = 'google_model'
PREF_ANTHROPIC_API_KEY = 'anthropic_api_key'
PREF_ANTHROPIC_MODEL = 'anthropic_model'
PREF_OPENROUTER_API_KEY = 'openrouter_api_key'
PREF_OPENROUTER_MODEL = 'openrouter_model'
PREF_OLLAMA_MODEL = 'ollama_model'
PREF_ROUTERAI_API_KEY = 'routerai_api_key'
PREF_ROUTERAI_MODEL = 'routerai_model'

# Default values
DEFAULT_OPENAI_MODEL = 'gpt-4o'
DEFAULT_GOOGLE_MODEL = 'gemini-2.5-flash'
DEFAULT_ANTHROPIC_MODEL = 'claude-sonnet-4-20250514'
DEFAULT_OPENROUTER_MODEL = 'google/gemini-3-flash-preview'
DEFAULT_OLLAMA_MODEL = 'gemini-3-flash-preview:cloud'
DEFAULT_ROUTERAI_MODEL = 'google/gemini-3-flash-preview'

# Provider names as displayed in UI
PROVIDER_OPENAI = 'OpenAI (ChatGPT)'
PROVIDER_GOOGLE = 'Google (Gemini)'
PROVIDER_ANTHROPIC = 'Anthropic (Claude)'
PROVIDER_OPENROUTER = 'OpenRouter'
PROVIDER_OLLAMA = 'Ollama'
PROVIDER_ROUTERAI = 'RouterAI'

AVAILABLE_PROVIDERS = [
    PROVIDER_OPENAI,
    PROVIDER_GOOGLE,
    PROVIDER_ANTHROPIC,
    PROVIDER_OPENROUTER,
    PROVIDER_OLLAMA,
    PROVIDER_ROUTERAI,
]


def get_current_provider() -> str:
    """Get the currently selected LLM provider."""
    return get_workbench_param(PREF_LLM_PROVIDER, PROVIDER_OPENROUTER)


def set_current_provider(provider: str) -> None:
    """Set the current LLM provider."""
    if provider in AVAILABLE_PROVIDERS:
        set_workbench_param(PREF_LLM_PROVIDER, provider)


def get_openai_api_key() -> str:
    """Get the OpenAI API key."""
    return get_workbench_param(PREF_OPENAI_API_KEY, '')


def set_openai_api_key(key: str) -> None:
    """Set the OpenAI API key."""
    set_workbench_param(PREF_OPENAI_API_KEY, key)


def get_openai_model() -> str:
    """Get the OpenAI model name."""
    return get_workbench_param(PREF_OPENAI_MODEL, DEFAULT_OPENAI_MODEL)


def set_openai_model(model: str) -> None:
    """Set the OpenAI model name."""
    set_workbench_param(PREF_OPENAI_MODEL, model)


def get_google_api_key() -> str:
    """Get the Google Gemini API key."""
    return get_workbench_param(PREF_GOOGLE_API_KEY, '')


def set_google_api_key(key: str) -> None:
    """Set the Google Gemini API key."""
    set_workbench_param(PREF_GOOGLE_API_KEY, key)


def get_google_model() -> str:
    """Get the Google Gemini model name."""
    return get_workbench_param(PREF_GOOGLE_MODEL, DEFAULT_GOOGLE_MODEL)


def set_google_model(model: str) -> None:
    """Set the Google Gemini model name."""
    set_workbench_param(PREF_GOOGLE_MODEL, model)


def get_anthropic_api_key() -> str:
    """Get the Anthropic Claude API key."""
    return get_workbench_param(PREF_ANTHROPIC_API_KEY, '')


def set_anthropic_api_key(key: str) -> None:
    """Set the Anthropic Claude API key."""
    set_workbench_param(PREF_ANTHROPIC_API_KEY, key)


def get_anthropic_model() -> str:
    """Get the Anthropic Claude model name."""
    return get_workbench_param(PREF_ANTHROPIC_MODEL, DEFAULT_ANTHROPIC_MODEL)


def set_anthropic_model(model: str) -> None:
    """Set the Anthropic Claude model name."""
    set_workbench_param(PREF_ANTHROPIC_MODEL, model)


def get_openrouter_api_key() -> str:
    """Get the OpenRouter API key."""
    return get_workbench_param(PREF_OPENROUTER_API_KEY, '')


def set_openrouter_api_key(key: str) -> None:
    """Set the OpenRouter API key."""
    set_workbench_param(PREF_OPENROUTER_API_KEY, key)


def get_openrouter_model() -> str:
    """Get the OpenRouter model name."""
    return get_workbench_param(PREF_OPENROUTER_MODEL, DEFAULT_OPENROUTER_MODEL)


def set_openrouter_model(model: str) -> None:
    """Set the OpenRouter model name."""
    set_workbench_param(PREF_OPENROUTER_MODEL, model)


def get_ollama_model() -> str:
    """Get the Ollama model name."""
    return get_workbench_param(PREF_OLLAMA_MODEL, DEFAULT_OLLAMA_MODEL)


def set_ollama_model(model: str) -> None:
    """Set the Ollama model name."""
    set_workbench_param(PREF_OLLAMA_MODEL, model)


def get_routerai_api_key() -> str:
    """Get the RouterAI API key."""
    return get_workbench_param(PREF_ROUTERAI_API_KEY, '')


def set_routerai_api_key(key: str) -> None:
    """Set the RouterAI API key."""
    set_workbench_param(PREF_ROUTERAI_API_KEY, key)


def get_routerai_model() -> str:
    """Get the RouterAI model name."""
    return get_workbench_param(PREF_ROUTERAI_MODEL, DEFAULT_ROUTERAI_MODEL)


def set_routerai_model(model: str) -> None:
    """Set the RouterAI model name."""
    set_workbench_param(PREF_ROUTERAI_MODEL, model)


def _call_openai_compatible_api(
    provider_name: str,
    url: str,
    api_key: str,
    model: str,
    system_prompt: str,
    user_prompt: str,
    log_callback: Optional[Callable] = None,
    extra_headers: Optional[dict] = None,
    extra_payload: Optional[dict] = None,
) -> str:
    """Call an OpenAI-compatible chat completions endpoint."""
    if not api_key:
        raise ValueError(f"{provider_name} API key not set. Please configure it in Workbench settings.")
    if requests is None:
        raise RuntimeError("The 'requests' library is required to call LLM APIs.")

    if log_callback:
        log_callback(f"Using {provider_name} with model: {model}")

    payload = {
        "model": model,
        "messages": [
            {"role": "system", "content": system_prompt},
            {"role": "user", "content": user_prompt},
        ],
        "temperature": 0.2,
        "max_tokens": 8192,
    }
    if extra_payload:
        payload.update(extra_payload)

    headers = {
        "Authorization": f"Bearer {api_key}",
        "Content-Type": "application/json",
    }
    if extra_headers:
        headers.update(extra_headers)

    if log_callback:
        log_callback(f"Sending request to {provider_name} API...")

    try:
        response = requests.post(url, json=payload, headers=headers, timeout=300)
        if response.status_code != 200:
            raise RuntimeError(
                f"{provider_name} API request failed with status {response.status_code}: {response.text}"
            )
        result = response.json()
        if "choices" not in result:
            error_info = result.get("error", {})
            error_message = error_info.get("message", "Unknown error")
            error_code = error_info.get("code", "unknown")
            error_detail = f"API error: {error_message} (code {error_code})"
            if log_callback:
                log_callback(f"ERROR: {error_detail}")
            raise RuntimeError(error_detail)
        if not result["choices"]:
            raise RuntimeError(f"{provider_name} API returned empty choices array.")
        generated_content = result["choices"][0]["message"]["content"]
        if not generated_content:
            raise RuntimeError(f"{provider_name} API returned empty content.")
        if log_callback:
            log_callback(f"Successfully received response from {provider_name} API")
        return generated_content
    except requests.exceptions.RequestException as e:
        raise RuntimeError(f"Network error when calling {provider_name} API: {str(e)}")


def call_openai_api(system_prompt: str, user_prompt: str, log_callback: Optional[Callable] = None) -> str:
    """Call LLM via OpenAI (ChatGPT) API."""
    return _call_openai_compatible_api(
        provider_name="OpenAI",
        url="https://api.openai.com/v1/chat/completions",
        api_key=get_openai_api_key(),
        model=get_openai_model(),
        system_prompt=system_prompt,
        user_prompt=user_prompt,
        log_callback=log_callback,
    )


def call_google_api(system_prompt: str, user_prompt: str, log_callback: Optional[Callable] = None) -> str:
    """Call LLM via Google Gemini API."""
    api_key = get_google_api_key()
    model = get_google_model()
    if not api_key:
        raise ValueError("Google (Gemini) API key not set. Please configure it in Workbench settings.")
    if requests is None:
        raise RuntimeError("The 'requests' library is required to call LLM APIs.")

    if log_callback:
        log_callback(f"Using Google (Gemini) with model: {model}")
        log_callback("Sending request to Google Gemini API...")

    url = f"https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent"
    payload = {
        "systemInstruction": {"parts": [{"text": system_prompt}]},
        "contents": [{"role": "user", "parts": [{"text": user_prompt}]}],
        "generationConfig": {
            "temperature": 0.2,
            "maxOutputTokens": 8192,
        },
    }
    headers = {
        "Content-Type": "application/json",
        "x-goog-api-key": api_key,
    }

    try:
        response = requests.post(url, json=payload, headers=headers, timeout=300)
        if response.status_code != 200:
            raise RuntimeError(
                f"Google Gemini API request failed with status {response.status_code}: {response.text}"
            )
        result = response.json()
        candidates = result.get("candidates", [])
        if not candidates:
            raise RuntimeError("Google Gemini API returned no candidates.")
        parts = candidates[0].get("content", {}).get("parts", [])
        generated_content = "".join(part.get("text", "") for part in parts)
        if not generated_content:
            raise RuntimeError("Google Gemini API returned empty content.")
        if log_callback:
            log_callback("Successfully received response from Google Gemini API")
        return generated_content
    except requests.exceptions.RequestException as e:
        raise RuntimeError(f"Network error when calling Google Gemini API: {str(e)}")


def call_anthropic_api(system_prompt: str, user_prompt: str, log_callback: Optional[Callable] = None) -> str:
    """Call LLM via Anthropic (Claude) Messages API."""
    api_key = get_anthropic_api_key()
    model = get_anthropic_model()
    if not api_key:
        raise ValueError("Anthropic (Claude) API key not set. Please configure it in Workbench settings.")
    if requests is None:
        raise RuntimeError("The 'requests' library is required to call LLM APIs.")

    if log_callback:
        log_callback(f"Using Anthropic (Claude) with model: {model}")
        log_callback("Sending request to Anthropic API...")

    payload = {
        "model": model,
        "max_tokens": 8192,
        "temperature": 0.2,
        "system": system_prompt,
        "messages": [{"role": "user", "content": user_prompt}],
    }
    headers = {
        "x-api-key": api_key,
        "anthropic-version": "2023-06-01",
        "Content-Type": "application/json",
    }

    try:
        response = requests.post(
            "https://api.anthropic.com/v1/messages",
            json=payload,
            headers=headers,
            timeout=300,
        )
        if response.status_code != 200:
            raise RuntimeError(
                f"Anthropic API request failed with status {response.status_code}: {response.text}"
            )
        result = response.json()
        blocks = result.get("content", [])
        generated_content = "".join(
            block.get("text", "") for block in blocks if block.get("type") == "text"
        )
        if not generated_content:
            raise RuntimeError("Anthropic API returned empty content.")
        if log_callback:
            log_callback("Successfully received response from Anthropic API")
        return generated_content
    except requests.exceptions.RequestException as e:
        raise RuntimeError(f"Network error when calling Anthropic API: {str(e)}")


def call_openrouter_api(system_prompt: str, user_prompt: str, log_callback: Optional[Callable] = None) -> str:
    """Call LLM via OpenRouter API."""
    return _call_openai_compatible_api(
        provider_name="OpenRouter",
        url="https://openrouter.ai/api/v1/chat/completions",
        api_key=get_openrouter_api_key(),
        model=get_openrouter_model(),
        system_prompt=system_prompt,
        user_prompt=user_prompt,
        log_callback=log_callback,
        extra_headers={
            "HTTP-Referer": "",
            "X-Title": "RobotCAD",
            "Cache-Control": "no-cache, no-store, must-revalidate",
            "Pragma": "no-cache",
            "Expires": "0",
        },
        extra_payload={
            "provider": {
                "allow_fallbacks": False,
                "order": [],
                "ignore": [],
            },
            "cache": {
                "control": {"no_store": True},
            },
        },
    )


def call_ollama_api(system_prompt: str, user_prompt: str, log_callback: Optional[Callable] = None) -> str:
    """Call LLM via Ollama API.
    
    Args:
        system_prompt: System instruction for the LLM.
        user_prompt: User's prompt.
        log_callback: Optional callback for logging progress.
    
    Returns:
        Generated content string.
    
    Raises:
        RuntimeError: If API call fails.
    """
    model = get_ollama_model()
    
    if log_callback:
        log_callback(f"Using Ollama with model: {model}")
    
    payload = {
        "model": model,
        "messages": [
            {"role": "system", "content": system_prompt},
            {"role": "user", "content": user_prompt}
        ],
        "stream": False,
        "options": {
            "temperature": 0.2,
            "num_predict": 8192
        }
    }
    
    if log_callback:
        log_callback("Sending request to Ollama API (localhost:11434)...")
    
    try:
        response = requests.post(
            "http://localhost:11434/api/chat",
            json=payload,
            timeout=600
        )
        
        if response.status_code == 200:
            result = response.json()
            generated_content = result.get("message", {}).get("content", "")
            if not generated_content:
                raise RuntimeError("Ollama API returned empty content.")
            if log_callback:
                log_callback("Successfully received response from Ollama API")
            return generated_content
        else:
            raise RuntimeError(
                f"Ollama API request failed with status {response.status_code}: {response.text}"
            )
    
    except requests.exceptions.RequestException as e:
        raise RuntimeError(f"Network error when calling Ollama API: {str(e)}")


def call_routerai_api(system_prompt: str, user_prompt: str, log_callback: Optional[Callable] = None) -> str:
    """Call LLM via RouterAI API."""
    return _call_openai_compatible_api(
        provider_name="RouterAI",
        url="https://routerai.ru/api/v1/chat/completions",
        api_key=get_routerai_api_key(),
        model=get_routerai_model(),
        system_prompt=system_prompt,
        user_prompt=user_prompt,
        log_callback=log_callback,
    )


def call_llm_provider(system_prompt: str, user_prompt: str, log_callback: Optional[Callable] = None) -> str:
    """Call LLM using the currently configured provider.
    
    Args:
        system_prompt: System instruction for the LLM.
        user_prompt: User's prompt.
        log_callback: Optional callback for logging progress.
    
    Returns:
        Generated content string.
    
    Raises:
        RuntimeError: If generation fails.
    """
    provider = get_current_provider()
    
    if log_callback:
        log_callback(f"Selected provider: {provider}")
    
    # disable cache
    system_prompt = system_prompt + '\n timestamp: ' + str(time.time())

    if provider == PROVIDER_OPENAI:
        return call_openai_api(system_prompt, user_prompt, log_callback)
    elif provider == PROVIDER_GOOGLE:
        return call_google_api(system_prompt, user_prompt, log_callback)
    elif provider == PROVIDER_ANTHROPIC:
        return call_anthropic_api(system_prompt, user_prompt, log_callback)
    elif provider == PROVIDER_OPENROUTER:
        return call_openrouter_api(system_prompt, user_prompt, log_callback)
    elif provider == PROVIDER_OLLAMA:
        return call_ollama_api(system_prompt, user_prompt, log_callback)
    elif provider == PROVIDER_ROUTERAI:
        return call_routerai_api(system_prompt, user_prompt, log_callback)
    else:
        raise RuntimeError(f"Unknown LLM provider: {provider}")
