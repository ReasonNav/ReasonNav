#!/usr/bin/env python3

import base64
import cv2
import numpy as np
import math
from mimetypes import guess_type
import asyncio
from typing import Optional, Tuple, Dict, Any, List
import os
from dotenv import load_dotenv
from openai import OpenAI
import requests

load_dotenv('/home/user/colcon_ws/src/mm_dev/config/.env')

SYSTEM_PROMPT = """
You are ChatGPT, a large language model trained by OpenAI.
Follow the user's instructions carefully.
Respond concisely, informatively, and helpfully.
If you're unsure about an answer, say so.
You have strong reasoning capabilities.
"""

class VLMClient:
    def __init__(self, api_key = os.getenv("OPENAI_API_KEY"), model:str = "gpt-4o"):
        self.api_key = api_key
        self.model = model
        self.client = OpenAI(api_key=self.api_key)
        # check if client is connected/api key works
        self.client.chat.completions.create(model=self.model, messages=[{'role': 'system', 'content': 'You are a helpful assistant.'}])
        
        # for web search
        self.bing_api_key = os.getenv("BING_API_KEY")
        self.endpoint = "https://api.bing.microsoft.com/v7.0/search"

        print(f"VLMClient initialized with model: {self.model}")
        
    def images_text_query_vlm(self, images: List[np.ndarray], prompt:str) -> Optional[str]:
        """
        Process multiple images with the VLM
        
        Args:
            images: List of CV2 images (numpy arrays)
            prompt: Text prompt to send with images
            
        Returns:
            result: VLM response or None if failed
        """
        image_data_urls = [self._image_to_data_url(image) for image in images]
        result = self._call_openai_api_multi(image_data_urls, prompt)
        return result
    
    def image_text_query_vlm(self, image: np.ndarray, prompt:str) -> Optional[str]:
        """
        For backward compatibility - process a single image
        """
        return self.images_text_query_vlm([image], prompt)
    
    def text_query_vlm(self, input_prompt):
        prompt = [
            { 'role':'system', 'content': "You are a helpful assistant." },
            {'role':'user','content': [
                {'type':'text','text': input_prompt},
            ]
            }
        ]
        response = self.client.chat.completions.create(model=self.model, messages=prompt, max_tokens=1000)
        return response.choices[0].message.content
    
    def search(self, query):
        # request
        params = {"q": query, "mkt": "en-US"}
        headers = {"Ocp-Apim-Subscription-Key": self.bing_api_key}

        response = requests.get(self.endpoint, headers=headers, params=params)
        response.raise_for_status()

        # Parse the response
        search_results = response.json()

        # if 'webPages' in search_results:
        #     results = search_results['webPages']['value']
        #     for idx, result in enumerate(results[:5]):  # Adjust the number as needed
        #         print(f"Result {idx + 1}:")
        #         print(f"Name: {result['name']}")
        #         print(f"URL: {result['url']}")
        #         print(f"Snippet: {result['snippet']}\n")

        prompt = f"""Analyze these Bing search results and return the best answer to the user request. 
        Return the shortest possible answer (e.g. if asked for room number return: Building Room#). 
        
        User request: {query}
        Bing results: {search_results}
        """
        vlm_result = self.text_query_vlm(prompt)
        return vlm_result
    
    def _image_to_data_url(self, image: np.ndarray) -> str:
        """
        Convert image to data URL format
        
        Args:
            image: CV2 image (numpy array)
            
        Returns:
            data_url: Image in data URL format
        """
        # Convert numpy array to data URL
        _, buffer = cv2.imencode('.jpg', image)
        base64_encoded = base64.b64encode(buffer).decode('utf-8')
        return f"data:image/jpeg;base64,{base64_encoded}"
    
    def _call_openai_api(self, image_data_url: str, prompt:str) -> Optional[str]:
        """
        Call OpenAI API with a single image (for backward compatibility)
        """
        return self._call_openai_api_multi([image_data_url], prompt)
    
    def _call_openai_api_multi(self, image_data_urls: List[str], prompt:str) -> Optional[str]:
        """
        Call OpenAI API with multiple images
        
        Args:
            image_data_urls: List of images in data URL format
            prompt: Text prompt to accompany the images
            
        Returns:
            text: VLM response or None if failed
        """
        # Prepare the image prompts
        img_prompts = [{'type': 'image_url', 'image_url': {'url': url}} for url in image_data_urls]
        
        # Create the full prompt
        prompt_messages = [
            {'role': 'system', 'content': {SYSTEM_PROMPT}},
            {'role': 'user', 'content': [
                {'type': 'text', 'text': prompt},
                *img_prompts
            ]}
        ]
        
        # Call the API
        response = self.client.chat.completions.create(
            model=self.model, 
            messages=prompt_messages, 
            max_tokens=1000
        )
        
        # Extract and return the text
        if response.choices and len(response.choices) > 0:
            return response.choices[0].message.content.strip()
        else:
            return None