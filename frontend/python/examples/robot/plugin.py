import asyncio
from queue import Queue
from typing import Tuple, List

# Thread-safe queue for tiles
tile_queue: Queue[Tuple[int, int, int, int, str]] = Queue()


# -----------------------
# Background async worker
# -----------------------
class AsyncTerrainDBWorker:
    def __init__(self, dsn: str, queue: Queue):
        self.dsn = dsn
        self.queue = queue
        self.pool = None
        self.running = False

    async def start(self):
        import asyncpg

        self.pool = await asyncpg.create_pool(dsn=self.dsn)
        async with self.pool.acquire() as conn:
            await conn.execute(
                """
            CREATE TABLE IF NOT EXISTS tile_layers (
                user_id INT NOT NULL,
                lod INT NOT NULL,
                x INT NOT NULL,
                y INT NOT NULL,
                layer_id INT NOT NULL,
                asset_path TEXT NOT NULL,
                PRIMARY KEY (user_id, lod, x, y, layer_id)
            );
            """
            )
        self.running = True
        asyncio.create_task(self.worker_loop())

    async def worker_loop(self):
        while self.running:
            tiles_batch = []

            # Pull all available tiles from sync queue
            while not self.queue.empty():
                try:
                    tiles_batch.append(self.queue.get_nowait())
                except Exception:
                    break

            if tiles_batch:
                await self._insert_batch(tiles_batch)

            # Sleep a bit to prevent busy loop
            await asyncio.sleep(0.01)

    async def _insert_batch(self, tiles: List[Tuple[int, int, int, int, str]]):
        async with self.pool.acquire() as conn:
            await conn.executemany(
                """
            INSERT INTO tile_layers (user_id, lod, x, y, layer_id, asset_path)
            VALUES ($1,$2,$3,$4,$5,$6)
            ON CONFLICT (user_id,lod,x,y,layer_id) DO UPDATE
            SET asset_path = EXCLUDED.asset_path
            """,
                tiles,
            )

    async def stop(self):
        self.running = False
        if self.pool:
            await self.pool.close()


async def main():
    # Start async DB worker
    worker = AsyncTerrainDBWorker(
        "postgres://xinyuy:123@localhost/robot_terrain_db", tile_queue
    )
    await worker.start()

    # Let DB worker process queue
    await asyncio.sleep(2)
    await worker.stop()


# Before run this code,ensure you have installed postgresql and setup database
# CREATE USER xinyuy WITH PASSWORD '123';
# CREATE DATABASE robot_terrain_db OWNER xinyuy;
# GRANT ALL PRIVILEGES ON DATABASE robot_terrain_db TO xinyuy;
if __name__ == "__main__":
    # Simulate synchronous C++ terrain generation
    # Here we just call a sync function
    for i in range(5):
        # Generated tile from C++ (sync)
        tile = (
            42,
            12,
            345 + i,
            678,
            0,
            f"/data/terrain/lod12/x{345+i}_y678_ground.bin",
        )
        # Push to async queue
        tile_queue.put(tile)
        print(f"Tile {tile[2]} ready, returning immediately to client")

    asyncio.run(main())
