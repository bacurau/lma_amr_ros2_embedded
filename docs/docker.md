# Instruções docker

Docker é um programa capaz de "virtualizar" um sistema operacional e fornecer
um ambiente padrão, o projeto que estamos usando do microros utiliza esta
ferramenta e fornece uma integração com a STM32CubeIDE para gerar a biblioteca
do micro ros.

Essas instruções se baseiam majoritariamente nas instruções fornecidas no
repositório do projeto de integração com a STM32CubeIDE. Existe a possibilidade
de que elas estejam desatualizadas no momento que você ler isso. Caso elas não
estejam funcionando visite [repositório do
projeto](https://github.com/micro-ROS/micro_ros_stm32cubemx_utils) para
instruções mais recentes.

## Rodando pela STM32CubeIDE

Abra o projeto na IDE, e navegue: `Project -> Properties -> C/C++ Build ->
Settings -> Build Steps` e na aba `Pre-build steps` em `Command` copie
(substitua jazzy pela versão do projeto):

```bash
docker pull microros/micro_ros_static_library_builder:jazzy && docker run --rm -v ${workspace_loc:/${ProjName}}:/project --env MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library_ide microros/micro_ros_static_library_builder:jazzy
```

## Windows 11

Eu (Kenji) não testei isso, mas há uma seção separada com instruções de como
rodar o docker pelo Windows 11 no link do repositório fornecido no início deste
documento, eu creio que o que foi descrito em `Rodando pela STM32CubeIDE` já
seja suficiente, mas caso haja algum problema, vale a pena olhar a documentação
deles.

## Linux

Teoricamente, caso você esteja rodando a STM32CubeIDE no Linux, o que está
descrito em `Rodando pela STM32CubeIDE` deve funcionar, mas note que se caso a
IDE tenha sido instalada pelo flatpak, alguns passos adicionais são
necessários.

### Rodando sem a IDE (recomendado)

Eu (Kenji) considero essa a opção mais simples de todas.

1. Compile o projeto pelo menos uma vez pela IDE antes de prosseguir, é de se
   esperar que a compilação falhe, dado que a biblioteca ainda não foi gerada,
   mas isso é necessário para que o script consiga identificar quais flags a
   IDE está usando para compilar o projeto.
2. Abra um terminal na raíz deste projeto.
3. Rode

    ```bash
    bash dev_scripts/docker.bash
    ```

    Isso pode demorar.

Garanta que algo semelhante a:

```bash
Found CFLAGS:
-------------
-ffunction-sections -fdata-sections -DSTM32CUBEIDE -DENOTSUP=1 ... <muitas outras flags>
-------------
```

tenha apareceido

Caso ele esteja vaizo como:

```bash
Found CFLAGS:
-------------

-------------
```

Significa que o script não encontrou as flags e ele irá falhar, como esse passo
demora, recomendo que você pare, resolva qualquer problema (provavelmente não
seguiu o passo 1), e tente novamente.

### Workarounds para o flatpak

1. É necessário adicionar `export PATH="${PATH}:/run/host/usr/bin" &&`, ao
   comando do docker, ficando:

    ``` bash
    export PATH="${PATH}:/run/host/usr/bin" && docker pull microros/micro_ros_static_library_builder:jazzy && docker run --rm -v ${workspace_loc:/${ProjName}}:/project --env MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library_ide microros/micro_ros_static_library_builder:jazzy
    ```

    Isso potencialmente pode ser adicionado permanentemente ao projeto, é
    improvável que afete o build no Windows, mas é necessário testar.
    [fonte](https://www.reddit.com/r/flatpak/comments/lm2lln/vscode_cant_access_usrbin_despite_access_granted/).

2. Utilizando o programa `flatseal`, é necessário fornecer o acesso ao CubeIDE
   ao arquivo: `/run/docker.sock`, e as seguintes permissões: `all system
   files` e `all system libraries, executables and static data`. Não tenho
   certeza se os dois são necessários, talvez só um seja suficiente.

    ![Imagem do flatseal](img/flatpak_workaround.png)

    [fonte](https://github.com/flathub/com.visualstudio.code/issues/55).
