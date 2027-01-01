FROM python:3.12-slim

ADD https://raw.githubusercontent.com/ruteclrp/dvi-bridge-standalone/main/bridge_assets/v8.1.0-beta-2/dvi-bridge-basic-v8.1.0-beta-2.rpi.tar.gz /tmp/bridge.tar.gz
RUN echo "1146acfbc6d0acba8d8e0377022f79fa0eb9fb45269b015b2eaddda4dd4e03c4  /tmp/bridge.tar.gz" | sha256sum -c - \
    && mkdir -p /opt/bridge \
    && tar -xzf /tmp/bridge.tar.gz -C /opt/bridge --strip-components=1 \
    && pip install --no-cache-dir -r /opt/bridge/requirements.txt \
    && rm /tmp/bridge.tar.gz

COPY run.py /opt/run.py
CMD ["python", "-u", "/opt/run.py"]
