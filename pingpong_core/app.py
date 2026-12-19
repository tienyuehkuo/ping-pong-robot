from pathlib import Path
import json
from fastapi import FastAPI
from fastapi.responses import HTMLResponse,FileResponse
from fastapi.staticfiles import StaticFiles
from .run import run,OUT
app=FastAPI(title='Ping-pong robot demo')
STATIC=Path(__file__).parent/'static'
app.mount('/static',StaticFiles(directory=STATIC),name='static')
@app.get('/',response_class=HTMLResponse)
def index():return (STATIC/'index.html').read_text()
@app.get('/api/result')
def result():
 p=OUT/'result.json'
 return json.loads(p.read_text()) if p.exists() else {'ready':False}
@app.get('/api/run')
def start_run():return run()
@app.get('/frames/{name}')
def frame(name:str):return FileResponse(OUT/name)
def main():
 import uvicorn; uvicorn.run(app,host='0.0.0.0',port=8000)
